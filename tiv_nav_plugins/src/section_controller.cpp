// Local controller for TIV. Cuts the plan into sections (forward, turn in place, reverse) and finishes them one by one:
// forward sections go to the inner controller (MPPI), turns and short slow reverses are driven here.
// Before every turn or reverse step the real rectangle is checked in the local costmap.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "blocked.hpp"
#include "pluginlib/class_loader.hpp"

namespace tiv_nav
{
namespace
{
constexpr double PI = 3.14159265358979323846;
double wrap(double a) {return std::remainder(a, 2 * PI);}
double yaw(const geometry_msgs::msg::Quaternion & q) {return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));}
struct Pose {double x, y, a;};
enum Kind {FORWARD, TURN, REVERSE};
struct Section {Kind kind; std::vector<Pose> p; double turn;};
}  // namespace

class SectionController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto n = parent.lock();
    logger_ = n->get_logger();
    tf_ = tf;
    ros_ = costmap_ros;
    auto p = [&](const char * k, double v) {
        nav2_util::declare_parameter_if_not_declared(n, name + "." + k, rclcpp::ParameterValue(v));
        return n->get_parameter(name + "." + k).as_double();
      };
    l_ = p("half_length", 0.30) + p("section_padding", 0.015);
    w_ = p("half_width", 0.22) + p("section_padding", 0.015);
    wz_ = p("turn_speed", 0.3);
    vb_ = p("reverse_speed", 0.05);
    nav2_util::declare_parameter_if_not_declared(
      n, name + ".primary_controller", rclcpp::ParameterValue(std::string("nav2_mppi_controller::MPPIController")));
    inner_ = loader_.createUniqueInstance(n->get_parameter(name + ".primary_controller").as_string());
    inner_->configure(parent, name, tf, costmap_ros);
  }
  void cleanup() override {inner_->cleanup(); inner_.reset();}
  void activate() override {inner_->activate();}
  void deactivate() override {inner_->deactivate();}
  void setSpeedLimit(const double & s, const bool & pc) override {inner_->setSpeedLimit(s, pc);}

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    // the planner gives the rest of the same path again: just go on
    if (k_ < sec_.size() && !path.poses.empty() && !raw_.poses.empty() && path.poses.size() <= raw_.poses.size()) {
      const size_t off = raw_.poses.size() - path.poses.size();
      bool same = path.header.frame_id == raw_.header.frame_id;
      for (size_t i = 0; same && i < path.poses.size(); ++i) {same = path.poses[i].pose == raw_.poses[off + i].pose;}
      if (same) {return;}
    }
    raw_ = path;
    header_ = path.header;
    sec_.clear();
    k_ = 0;
    fresh_ = true;
    const size_t n = path.poses.size();
    if (!n) {return;}
    std::vector<Pose> p;
    for (const auto & q : path.poses) {p.push_back({q.pose.position.x, q.pose.position.y, yaw(q.pose.orientation)});}
    for (size_t i = 1; i < n; ++i) {
      const double dx = p[i].x - p[i - 1].x, dy = p[i].y - p[i - 1].y, da = wrap(p[i].a - p[i - 1].a);
      Kind k = TURN;
      if (std::hypot(dx, dy) > 1e-3) {k = dx * std::cos(p[i].a) + dy * std::sin(p[i].a) >= 0 ? FORWARD : REVERSE;} else if (std::abs(da) < 1e-4) {continue;}
      if (sec_.empty() || sec_.back().kind != k) {sec_.push_back({k, {p[i - 1]}, 0.0});}
      sec_.back().p.push_back(p[i]);
      if (k == TURN) {sec_.back().turn += da;}
    }
    // a small turn before driving on is left to the forward controller
    for (size_t i = 0; i + 1 < sec_.size(); ) {
      if (sec_[i].kind == TURN && std::abs(sec_[i].turn) < 0.3 && sec_[i + 1].kind == FORWARD) {sec_.erase(sec_.begin() + i);} else {++i;}
    }
    std::vector<Section> m;     // forward sections that now touch become one
    for (auto & s : sec_) {
      if (!m.empty() && m.back().kind == s.kind && s.kind == FORWARD) {
        m.back().p.insert(m.back().p.end(), s.p.begin() + 1, s.p.end());
      } else {m.push_back(s);}
    }
    sec_ = m;
    end_ = p.back();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & vel, nav2_core::GoalChecker * gc) override
  {
    const auto c = compute(pose, vel, gc);
    static const char * K[] = {"forward", "turn", "reverse"};
    if (k_ < sec_.size() && ++count_ % 10 == 0) {
      RCLCPP_DEBUG(logger_, "section %zu/%zu %s v %.2f w %.2f still %d", k_ + 1, sec_.size(), K[sec_[k_].kind], c.twist.linear.x, c.twist.angular.z, still_);
    }
    return c;
  }

private:
  geometry_msgs::msg::TwistStamped compute(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & vel, nav2_core::GoalChecker * gc)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = pose.header;
    const Pose o{pose.pose.position.x, pose.pose.position.y, yaw(pose.pose.orientation)};
    Pose r = o;
    try {
      const auto t = tf_->lookupTransform(header_.frame_id, pose.header.frame_id, tf2::TimePointZero).transform;
      const double a = yaw(t.rotation);
      r = {t.translation.x + o.x * std::cos(a) - o.y * std::sin(a), t.translation.y + o.x * std::sin(a) + o.y * std::cos(a), wrap(o.a + a)};
    } catch (const std::exception & e) {throw nav2_core::PlannerException(std::string("no transform to the plan: ") + e.what());}

    map_ = r;
    while (k_ < sec_.size()) {
      Section & s = sec_[k_];
      const Pose & e = s.p.back();
      const double dist = std::hypot(e.x - r.x, e.y - r.y);
      if (s.kind == TURN) {
        double left = wrap(e.a - r.a);
        // keep the planned side of a big turn: the other side may have no room
        if (std::abs(left) > 2.4 && std::abs(s.turn) > 1.5 && left * s.turn < 0) {left += std::copysign(2 * PI, s.turn);}
        if (std::abs(left) < 0.08) {next(); continue;}
        cmd.twist.angular.z = turn(o, left);
        return cmd;
      }
      const double back = (r.x - e.x) * std::cos(e.a) + (r.y - e.y) * std::sin(e.a);   // > 0: robot is in front of the end
      if (s.kind == REVERSE) {
        if (dist < 0.03 || (back < 0.01 && dist < 0.3)) {next(); continue;}
        cmd.twist = creep(s, o, r, -1);
        return cmd;
      }
      const bool last = k_ + 1 == sec_.size();
      if (dist < (last ? 0.03 : 0.05) || (back > -0.03 && dist < 0.2)) {next(); continue;}
      if (fresh_) {
        // look 20 cm ahead on the section: far off its direction means turn first
        size_t i = 0;
        double bd = 1e9;
        for (size_t j = 0; j < s.p.size(); ++j) {
          const double d = std::hypot(s.p[j].x - r.x, s.p[j].y - r.y);
          if (d < bd) {bd = d; i = j;}
        }
        while (i + 1 < s.p.size() && std::hypot(s.p[i].x - r.x, s.p[i].y - r.y) < 0.2) {++i;}
        const double off = wrap(std::atan2(s.p[i].y - r.y, s.p[i].x - r.x) - r.a);
        if (std::abs(off) > (turning_ ? 0.15 : 0.7) && dist > 0.12) {
          turning_ = true;
          cmd.twist.angular.z = turn(o, off);
          return cmd;
        }
        turning_ = false;
        fresh_ = false;
        inner_->setPlan(message(s));
        still_ = 0;
      }
      // right beside an object the sampling controller may find nothing and stand still: then follow the
      // planned line slowly for a while, with the body checked against the costmap
      const double now = rclcpp::Time(pose.header.stamp).seconds();
      if (now < creep_until_) {
        cmd.twist = creep(s, o, r, 1);
        return cmd;
      }
      std::string why;
      try {cmd = inner_->computeVelocityCommands(pose, vel, gc);} catch (const std::exception & e) {
        why = e.what();     // MPPI "Optimizer fail" is no PlannerException and would abort the goal at once
        still_ = 12;
      }
      if (!why.empty() || std::hypot(cmd.twist.linear.x, 0.3 * cmd.twist.angular.z) < 0.02) {++still_;} else {still_ = 0;}
      if (still_ >= 12) {     // 0.6 s at 20 Hz
        still_ = 0;
        cmd.twist = creep(s, o, r, 1);
        creep_until_ = now + 2.5;
        RCLCPP_INFO(logger_, "standing still, following the line slowly");
        return cmd;
      }
      if (!why.empty()) {throw nav2_core::PlannerException(why);}
      if (!last) {     // arrive slowly where the robot has to stop anyway, same curve
        const double f = std::clamp(dist / 0.15, 0.35, 1.0);
        cmd.twist.linear.x *= f;
        cmd.twist.angular.z *= f;
      }
      return cmd;
    }
    // every section done: only the goal direction may be missing
    const double left = wrap(end_.a - r.a);
    if (std::abs(left) > 0.05) {cmd.twist.angular.z = turn(o, left);}
    return cmd;
  }

private:
  void next() {++k_; fresh_ = true; turning_ = false;}

  // follow the section line at low speed, dir 1 forward / -1 backward; throws when the body would touch something
  geometry_msgs::msg::Twist creep(const Section & s, const Pose & o, const Pose & r, int dir)
  {
    size_t i = 0;
    double bd = 1e9;
    for (size_t j = 0; j < s.p.size(); ++j) {
      const double d = std::hypot(s.p[j].x - r.x, s.p[j].y - r.y);
      if (d < bd) {bd = d; i = j;}
    }
    const Pose & q = s.p[std::min(i + 1, s.p.size() - 1)];
    const double ey = -(q.x - r.x) * std::sin(q.a) + (q.y - r.y) * std::cos(q.a);
    geometry_msgs::msg::Twist t;
    t.linear.x = dir * vb_;
    t.angular.z = std::clamp(1.5 * wrap(q.a + dir * 1.5 * ey - r.a), -0.2, 0.2);
    for (double d = 0.03; d < 0.1; d += 0.03) {
      if (!free({o.x + dir * d * std::cos(o.a), o.y + dir * d * std::sin(o.a), o.a + t.angular.z * d / vb_ * 0.5}, margin(o))) {
        BlockedMoves::get().add(r.x, r.y, r.a, dir, 0);
        throw nav2_core::PlannerException(dir < 0 ? "something behind, not reversing" : "something ahead, not creeping on");
      }
    }
    return t;
  }

  // how deep the nearest object may be inside the margin: not at all, or not deeper than it already is,
  // so the robot can leave a place beside an object but never gets nearer to it
  double margin(const Pose & o) const {const double d = depth(o); return d > 0 ? d + 0.002 : 0.0;}

  double turn(const Pose & o, double left)
  {
    const double cut = margin(o);
    const double look = std::min(std::abs(left), 0.3);
    for (double d = 0.06; d <= look + 1e-6; d += 0.06) {
      if (!free({o.x, o.y, o.a + std::copysign(d, left)}, cut)) {
        BlockedMoves::get().add(map_.x, map_.y, map_.a, 0, left > 0 ? 1 : -1);
        throw nav2_core::PlannerException("no room to turn here");
      }
    }
    return std::copysign(std::clamp(1.5 * std::abs(left), 0.12, wz_), left);
  }

  bool free(const Pose & p, double cut) const {return depth(p) <= cut;}

  // how far the deepest lethal cell is inside the rectangle with its margin, 0: none
  double depth(const Pose & p) const
  {
    auto * c = ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*c->getMutex());
    const double r = c->getResolution(), e = std::hypot(l_, w_), cs = std::cos(p.a), sn = std::sin(p.a);
    const int W = c->getSizeInCellsX(), H = c->getSizeInCellsY();
    const int i0 = std::max(0, int((p.x - e - c->getOriginX()) / r)), i1 = std::min(W - 1, int((p.x + e - c->getOriginX()) / r));
    const int j0 = std::max(0, int((p.y - e - c->getOriginY()) / r)), j1 = std::min(H - 1, int((p.y + e - c->getOriginY()) / r));
    double m = 0;
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        if (c->getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
        const double dx = c->getOriginX() + (i + .5) * r - p.x, dy = c->getOriginY() + (j + .5) * r - p.y;
        m = std::max(m, std::min(l_ - std::abs(dx * cs + dy * sn), w_ - std::abs(-dx * sn + dy * cs)));
      }
    }
    return m;
  }

  nav_msgs::msg::Path message(const Section & s) const
  {
    nav_msgs::msg::Path m;
    m.header = header_;
    for (size_t i = 0; i < s.p.size(); ++i) {     // about 2.5 cm apart, as the inner controller expects
      const Pose & a = s.p[i ? i - 1 : 0], & b = s.p[i];
      const int n = i ? std::max(1, int(std::hypot(b.x - a.x, b.y - a.y) / 0.025)) : 1;
      for (int j = 1; j <= n; ++j) {
        const double f = double(j) / n, h = a.a + f * wrap(b.a - a.a);
        geometry_msgs::msg::PoseStamped q;
        q.header = header_;
        q.pose.position.x = a.x + f * (b.x - a.x); q.pose.position.y = a.y + f * (b.y - a.y);
        q.pose.orientation.z = std::sin(h / 2); q.pose.orientation.w = std::cos(h / 2);
        m.poses.push_back(q);
      }
    }
    return m;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("SectionController")};
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  pluginlib::UniquePtr<nav2_core::Controller> inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> ros_;
  double l_, w_, wz_, vb_;
  std_msgs::msg::Header header_;
  nav_msgs::msg::Path raw_;
  std::vector<Section> sec_;
  size_t k_{0};
  bool fresh_{true}, turning_{false};
  int still_{0}, count_{0};
  double creep_until_{0};
  Pose end_{0, 0, 0}, map_{0, 0, 0};
};
}  // namespace tiv_nav
PLUGINLIB_EXPORT_CLASS(tiv_nav::SectionController, nav2_core::Controller)
