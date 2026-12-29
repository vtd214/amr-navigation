// Global planner for TIV. Searches (x, y, heading) with the real 60 x 44 cm rectangle: forward arcs, turns in place and,
// only when there is no other way, short reverses (at most max_reverse per piece).
//  - The start is the exact robot pose. Map cells already under the robot are map or pose error and are ignored.
//  - A goal the body does not fit in ends at the nearest pose it does fit in (goal_radius, any heading if needed).
//  - The previous path is returned again while it is still free, so the robot does not change its mind.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <vector>
#include "nav2_core/exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "blocked.hpp"
#include "seen.hpp"

namespace tiv_nav
{
namespace
{
constexpr int NT = 48;
constexpr float INF = 1e9f;
constexpr double PI = 3.14159265358979323846;
double wrap(double a) {return std::remainder(a, 2 * PI);}
int bin(double a) {int k = static_cast<int>(std::lround(a * NT / (2 * PI))) % NT; return k < 0 ? k + NT : k;}
struct Pose {double x, y, a;};
struct State {Pose p; int parent; float g; float rev; int8_t dir;};   // dir: 1 forward, -1 reverse, 0 turn, 2 start
}  // namespace

class BodyPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto n = parent.lock();
    logger_ = n->get_logger();
    clock_ = n->get_clock();
    name_ = name;
    ros_ = costmap_ros;
    auto p = [&](const char * k, double v) {
        nav2_util::declare_parameter_if_not_declared(n, name + "." + k, rclcpp::ParameterValue(v));
        return n->get_parameter(name + "." + k).as_double();
      };
    l_ = p("half_length", 0.30);
    w_ = p("half_width", 0.22);
    pad_ = p("padding", 0.03);
    pad_min_ = p("padding_min", 0.02);
    pad_tight_ = p("padding_tight", 0.015);
    pad_keep_ = p("padding_keep", 0.01);
    goal_radius_ = p("goal_radius", 0.30);
    max_rev_ = p("max_reverse", 0.5);
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto t0 = std::chrono::steady_clock::now();
    const Pose s = from(start.pose), g = from(goal.pose);
    const bool same = !last_.empty() && std::hypot(g.x - last_goal_.x, g.y - last_goal_.y) < 0.01 &&
      std::abs(wrap(g.a - last_goal_.a)) < 0.02;
    blocked_ = BlockedMoves::get().recent();
    bool news = false;     // the controller could not do a move of the current path
    for (const auto & b : blocked_) {news = news || b.t > made_;}
    load(s, !(same && loose_));
    if (same && !news) {
      auto rest = remaining(s);
      if (!rest.empty()) {return message(rest, goal.header.frame_id);}
    }
    if (same && loose_) {load(s, true);}
    last_.clear();
    std::vector<Pose> path;
    int how = 0;
    // enough room first, then the 2 cm the controller accepts; reverse only when forward and turning find nothing
    const auto tries = [&]() {
        for (const auto & t : {std::pair<double, bool>{pad_, false}, {pad_min_, false}, {pad_, true}, {pad_min_, true}}) {
          ++how;
          if (search(s, g, t.first, t.second, path)) {return true;}
        }
        return false;
      };
    loose_ = false;
    if (!tries() && old_) {
      // something remembered may be gone by now: go and look, the lidar decides when the robot is there
      load(s, false);
      loose_ = tries();
      if (!loose_) {load(s, true);}
    }
    // last of all the margin the controller itself keeps when it follows the line slowly
    if (path.empty()) {how = 9; search(s, g, pad_tight_, true, path);}
    if (path.empty()) {throw nav2_core::PlannerException("no way for the body to the goal");}
    last_ = path;
    last_goal_ = g;
    at_ = 0;
    made_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      logger_, "new path: try %d, %zu poses, end %.2f m / %.0f deg from the goal, %.0f ms", how, path.size(),
      std::hypot(path.back().x - g.x, path.back().y - g.y), std::abs(wrap(path.back().a - g.a)) * 180 / PI,
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    return message(path, goal.header.frame_id);
  }

private:
  static Pose from(const geometry_msgs::msg::Pose & p)
  {
    const auto & q = p.orientation;
    return {p.position.x, p.position.y, std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
  }

  bool barred(const Pose & p, int dir, int sign) const
  {
    for (const auto & b : blocked_) {
      if (b.dir == dir && b.sign == sign && std::hypot(b.x - p.x, b.y - p.y) < 0.05 && std::abs(wrap(b.a - p.a)) < 0.2) {return true;}
    }
    return false;
  }

  // the lethal cells in 2.5 cm and their distance field; with_old: also objects not seen for a while
  void load(const Pose & s, bool with_old)
  {
    auto * c = ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*c->getMutex());
    const int w = c->getSizeInCellsX(), h = c->getSizeInCellsY();
    const double r = c->getResolution();
    const int fine = std::max(1, int(std::lround(r / 0.025)));
    ox_ = c->getOriginX(); oy_ = c->getOriginY(); r_ = r / fine; W_ = w * fine; H_ = h * fine;
    std::vector<uint8_t> big(w * h);
    for (int k = 0; k < w * h; ++k) {big[k] = c->getCharMap()[k] == nav2_costmap_2d::LETHAL_OBSTACLE;}
    lock.unlock();
    std::vector<SeenPoint> pts;
    std::vector<unsigned int> mine;
    if (SeenObjects::get().read(w, h, ox_, oy_, pts, mine)) {for (const auto k : mine) {big[k] = 0;}}
    occ_.assign(W_ * H_, 0);
    old_ = 0;
    const double m = 0.04, cs = std::cos(s.a), sn = std::sin(s.a);
    const auto mark = [&](int i, int j) {
        const double dx = ox_ + (i + .5) * r_ - s.x, dy = oy_ + (j + .5) * r_ - s.y;
        if (std::abs(dx * cs + dy * sn) < l_ + m && std::abs(-dx * sn + dy * cs) < w_ + m) {return;}
        occ_[j * W_ + i] = 1;
      };
    for (int j = 0; j < H_; ++j) {
      for (int i = 0; i < W_; ++i) {if (big[(j / fine) * w + i / fine]) {mark(i, j);}}
    }
    for (const auto & p : pts) {
      if (p.old) {++old_;}
      if (p.old && !with_old) {continue;}
      const int i = std::floor((p.x - ox_) / r_), j = std::floor((p.y - oy_) / r_);
      if (i >= 0 && j >= 0 && i < W_ && j < H_) {mark(i, j);}
    }
    // squared distance transform (Felzenszwalb), rows then columns
    dist_.assign(W_ * H_, 0.f);
    for (int k = 0; k < W_ * H_; ++k) {dist_[k] = occ_[k] ? 0.f : 1e8f;}
    std::vector<float> f, d;
    std::vector<int> v;
    std::vector<float> z;
    auto line = [&](int n, auto idx) {
        f.resize(n); d.resize(n); v.resize(n); z.resize(n + 1);
        for (int q = 0; q < n; ++q) {f[q] = dist_[idx(q)];}
        int k = 0; v[0] = 0; z[0] = -INF; z[1] = INF;
        for (int q = 1; q < n; ++q) {
          float x;
          while (true) {
            x = ((f[q] + float(q) * q) - (f[v[k]] + float(v[k]) * v[k])) / (2.f * (q - v[k]));
            if (x > z[k] || k == 0) {break;}
            --k;
          }
          if (x <= z[k]) {v[k] = q; z[k + 1] = INF;} else {++k; v[k] = q; z[k] = x; z[k + 1] = INF;}
        }
        k = 0;
        for (int q = 0; q < n; ++q) {
          while (z[k + 1] < q) {++k;}
          d[q] = float(q - v[k]) * (q - v[k]) + f[v[k]];
        }
        for (int q = 0; q < n; ++q) {dist_[idx(q)] = d[q];}
      };
    for (int j = 0; j < H_; ++j) {line(W_, [&](int q) {return j * W_ + q;});}
    for (int i = 0; i < W_; ++i) {line(H_, [&](int q) {return q * W_ + i;});}
    for (auto & q : dist_) {q = std::sqrt(q) * r_;}
  }

  double clear(double x, double y) const
  {
    const int i = std::floor((x - ox_) / r_), j = std::floor((y - oy_) / r_);
    return i < 0 || j < 0 || i >= W_ || j >= H_ ? 0.0 : dist_[j * W_ + i];
  }

  bool free(const Pose & p, double pad) const
  {
    const double L = l_ + pad, B = w_ + pad, d = clear(p.x, p.y);
    if (d > std::hypot(L, B) + r_) {return true;}
    if (d < B - r_) {return false;}
    const double c = std::cos(p.a), s = std::sin(p.a), ex = L * std::abs(c) + B * std::abs(s), ey = L * std::abs(s) + B * std::abs(c);
    const int i0 = std::max(0, int((p.x - ex - ox_) / r_)), i1 = std::min(W_ - 1, int((p.x + ex - ox_) / r_));
    const int j0 = std::max(0, int((p.y - ey - oy_) / r_)), j1 = std::min(H_ - 1, int((p.y + ey - oy_) / r_));
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        if (!occ_[j * W_ + i]) {continue;}
        const double dx = ox_ + (i + .5) * r_ - p.x, dy = oy_ + (j + .5) * r_ - p.y;
        if (std::abs(dx * c + dy * s) < L && std::abs(-dx * s + dy * c) < B) {return false;}
      }
    }
    return true;
  }

  // what is left of the last path, if the robot is still on it and it is still free
  std::vector<Pose> remaining(const Pose & s)
  {
    size_t best = at_;
    double bd = 1e9, run = 0;
    for (size_t i = at_; i < last_.size() && run < 1.0; ++i) {
      if (i > at_) {
        run += std::hypot(last_[i].x - last_[i - 1].x, last_[i].y - last_[i - 1].y) + 0.3 * std::abs(wrap(last_[i].a - last_[i - 1].a));
      }
      const double d = std::hypot(last_[i].x - s.x, last_[i].y - s.y) + 0.3 * std::abs(wrap(last_[i].a - s.a));
      if (d < bd) {bd = d; best = i;}
    }
    if (bd > 0.25 || std::hypot(last_[best].x - s.x, last_[best].y - s.y) > 0.15) {return {};}
    for (size_t i = best; i < last_.size(); ++i) {
      if (!free(last_[i], pad_keep_)) {return {};}
    }
    at_ = best;
    return {last_.begin() + best, last_.end()};
  }

  bool search(const Pose & s, const Pose & g, double pad, bool reverse, std::vector<Pose> & out)
  {
    const double R = 0.05;     // state cells
    const int W = std::ceil(W_ * r_ / R), H = std::ceil(H_ * r_ / R);
    auto cell = [&](double x, double y) {
        const int i = std::floor((x - ox_) / R), j = std::floor((y - oy_) / R);
        return i < 0 || j < 0 || i >= W || j >= H ? -1 : j * W + i;
      };
    // 2D distance to the goal area as heuristic
    std::vector<float> h(W * H, INF);
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    auto open2 = [&](int k) {return clear(ox_ + (k % W + .5) * R, oy_ + (k / W + .5) * R) > w_ + pad - R;};
    for (int k = 0; k < W * H; ++k) {
      if (std::hypot(ox_ + (k % W + .5) * R - g.x, oy_ + (k / W + .5) * R - g.y) < goal_radius_ + R && open2(k)) {h[k] = 0; q.push({0, k});}
    }
    while (!q.empty()) {
      const auto [d, k] = q.top(); q.pop();
      if (d > h[k]) {continue;}
      for (int b = -1; b <= 1; ++b) {
        for (int a = -1; a <= 1; ++a) {
          const int i = k % W + a, j = k / W + b, m = j * W + i;
          if ((!a && !b) || i < 0 || j < 0 || i >= W || j >= H) {continue;}
          const float e = d + R * ((a && b) ? 1.4142f : 1.f);
          if (e < h[m] && open2(m)) {h[m] = e; q.push({e, m});}
        }
      }
    }
    std::vector<int> seen(W * H * NT, -1);
    std::vector<int8_t> ok(W * H * NT, -1);
    std::vector<State> st;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> o;
    auto push = [&](const State & n) {
        const int c = cell(n.p.x, n.p.y);
        if (c < 0) {return;}
        const int k = c * NT + bin(n.p.a);
        if (seen[k] >= 0 && st[seen[k]].g <= n.g + 1e-4f) {return;}
        float hh = h[c];
        if (hh >= INF) {
          if (n.dir != 2) {return;}
          hh = 0;
        }
        if (n.dir != 2 && !free(n.p, pad)) {return;}
        seen[k] = st.size();
        st.push_back(n);
        o.push({n.g + 0.92f * hh, int(st.size()) - 1});
      };
    push({s, -1, 0.f, 0.f, 2});
    float best = INF;
    int bi = -1;
    const double step = 0.08;
    int count = 0;
    while (!o.empty()) {
      const auto [f, k] = o.top(); o.pop();
      if (f >= best || ++count > 600000) {break;}
      const State n = st[k];
      if (seen[cell(n.p.x, n.p.y) * NT + bin(n.p.a)] != k) {continue;}
      const double dg = std::hypot(n.p.x - g.x, n.p.y - g.y), da = std::abs(wrap(n.p.a - g.a));
      if (dg < goal_radius_) {
        const float t = n.g + 4.0 * std::max(0.0, dg - 0.04) + 4.0 * std::max(0.0, da - 0.07);
        if (t < best) {best = t; bi = k;}
      }
      for (int turn = -1; turn <= 1; turn += 2) {
        if (barred(n.p, 0, turn)) {continue;}
        State m = n;
        m.p.a = wrap(n.p.a + turn * 2 * PI / NT);
        m.parent = k; m.dir = 0; m.rev = 0;
        m.g += 0.4 * 2 * PI / NT + (n.dir == 0 ? 0.f : 0.15f);
        push(m);
      }
      for (int dir = 1; dir >= (reverse ? -1 : 1); dir -= 2) {
        if (dir < 0 && n.rev + step > max_rev_) {continue;}
        if (barred(n.p, dir, 0)) {continue;}
        for (const double c : {0.0, 1.25, -1.25, 2.5, -2.5}) {
          if (dir < 0 && std::abs(c) > 2) {continue;}
          State m = n;
          const double a = n.p.a + dir * step * c / 2;
          m.p.x += dir * step * std::cos(a); m.p.y += dir * step * std::sin(a);
          m.p.a = wrap(n.p.a + dir * step * c);
          m.parent = k; m.dir = dir; m.rev = dir < 0 ? n.rev + step : 0.f;
          const double near = std::clamp((0.45 - clear(m.p.x, m.p.y)) / 0.2, 0.0, 1.0);
          m.g += step * (1 + 1.2 * near + 0.08 * std::abs(c)) * (dir < 0 ? 3 : 1) + (n.dir == dir || n.dir == 2 ? 0.f : 0.15f);
          push(m);
        }
      }
    }
    if (bi < 0) {return false;}
    std::vector<State> p;
    for (int k = bi; k >= 0; k = st[k].parent) {p.push_back(st[k]);}
    std::reverse(p.begin(), p.end());
    out.clear();
    size_t i = 0;
    out.push_back(p[0].p);
    while (i + 1 < p.size()) {     // piece of one kind: turn, forward or reverse
      size_t j = i + 1;
      while (j + 1 < p.size() && p[j + 1].dir == p[j].dir) {++j;}
      std::vector<Pose> seg;
      for (size_t k = i; k <= j; ++k) {seg.push_back(p[k].p);}
      if (p[j].dir) {smooth(seg, p[j].dir, pad);}
      out.insert(out.end(), seg.begin() + 1, seg.end());
      i = j;
    }
    if (std::hypot(out.back().x - g.x, out.back().y - g.y) < 0.06 && std::abs(wrap(out.back().a - g.a)) < 0.15 && free(g, pad)) {
      out.push_back({out.back().x, out.back().y, g.a});
    }
    if (out.size() < 2) {out.push_back(out.back());}
    return true;
  }

  // pull a driven piece straight, ends fixed; kept only where the body still fits
  void smooth(std::vector<Pose> & s, int dir, double pad) const
  {
    if (s.size() < 4) {return;}
    std::vector<Pose> t = s;
    for (int it = 0; it < 60; ++it) {
      for (size_t i = 2; i + 2 < t.size(); ++i) {
        t[i].x += 0.2 * (s[i].x - t[i].x) + 0.4 * (t[i - 1].x + t[i + 1].x - 2 * t[i].x);
        t[i].y += 0.2 * (s[i].y - t[i].y) + 0.4 * (t[i - 1].y + t[i + 1].y - 2 * t[i].y);
      }
    }
    for (size_t i = 2; i + 2 < t.size(); ++i) {
      t[i].a = std::atan2(dir * (t[i + 1].y - t[i - 1].y), dir * (t[i + 1].x - t[i - 1].x));
      if (!free(t[i], pad)) {return;}
    }
    s = t;
  }

  nav_msgs::msg::Path message(const std::vector<Pose> & p, const std::string & frame) const
  {
    nav_msgs::msg::Path m;
    m.header.frame_id = frame;
    m.header.stamp = clock_->now();
    for (const auto & q : p) {
      geometry_msgs::msg::PoseStamped s;
      s.header = m.header;
      s.pose.position.x = q.x; s.pose.position.y = q.y;
      s.pose.orientation.z = std::sin(q.a / 2); s.pose.orientation.w = std::cos(q.a / 2);
      m.poses.push_back(s);
    }
    return m;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("BodyPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> ros_;
  double l_, w_, pad_, pad_min_, pad_tight_, pad_keep_, goal_radius_, max_rev_;
  int W_{0}, H_{0};
  double r_{0.05}, ox_{0}, oy_{0};
  std::vector<uint8_t> occ_;
  std::vector<float> dist_;
  std::vector<Pose> last_;
  std::vector<Blocked> blocked_;
  std::chrono::steady_clock::time_point made_{};
  Pose last_goal_{0, 0, 0};
  size_t at_{0};
  bool loose_{false};
  int old_{0};
};
}  // namespace tiv_nav
PLUGINLIB_EXPORT_CLASS(tiv_nav::BodyPlanner, nav2_core::GlobalPlanner)
