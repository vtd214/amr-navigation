// Lidar obstacle layer with a memory, used by both costmaps so that planner and controller see the same objects.
// Every cell has a score: a hit adds, a beam passing through takes a little away. One wrong beam does not mark, and a thin
// leg that is missed by a scan now and then is not forgotten. The memory lives in the odom frame; when the localisation
// corrects the robot pose, all remembered objects move with it instead of staying at the old, wrong place in the map.
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "seen.hpp"

namespace tiv_nav
{
class MemoryLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto n = node_.lock();
    auto p = [&](const char * k, double v) {
        declareParameter(k, rclcpp::ParameterValue(v));
        return n->get_parameter(name_ + "." + k).as_double();
      };
    declareParameter("topic", rclcpp::ParameterValue(std::string("/scan_filtered")));
    declareParameter("frame", rclcpp::ParameterValue(std::string("odom")));
    declareParameter("base_frame", rclcpp::ParameterValue(std::string("base_footprint")));
    frame_ = n->get_parameter(name_ + ".frame").as_string();
    base_ = n->get_parameter(name_ + ".base_frame").as_string();
    hit_ = p("hit", 3.0);
    miss_ = p("miss", 1.0);
    cap_ = p("cap", 15.0);
    mark_ = p("mark", 6.0);
    range_ = p("range", 5.0);
    clear_range_ = p("clear_range", 6.0);
    keep_ = p("keep_seconds", 90.0);
    old_ = p("old_seconds", 4.0);
    near_ = p("old_distance", 0.8);
    l_ = p("half_length", 0.30);
    w_ = p("half_width", 0.22);
    rclcpp::SubscriptionOptions o;
    o.callback_group = callback_group_;
    sub_ = n->create_subscription<sensor_msgs::msg::LaserScan>(
      n->get_parameter(name_ + ".topic").as_string(), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {scan(*m);}, o);
    enabled_ = true;
    current_ = true;
  }

  // the behavior tree clears costmaps when it is stuck; the memory corrects itself, so nothing is thrown away
  void reset() override {current_ = true;}
  bool isClearable() override {return false;}

  void updateBounds(double, double, double, double * x0, double * y0, double * x1, double * y1) override
  {
    // remembered objects can move with the localisation: always redraw everything
    auto * c = layered_costmap_->getCostmap();
    *x0 = std::min(*x0, c->getOriginX());
    *y0 = std::min(*y0, c->getOriginY());
    *x1 = std::max(*x1, c->getOriginX() + c->getSizeInMetersX());
    *y1 = std::max(*y1, c->getOriginY() + c->getSizeInMetersY());
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & m, int, int, int, int) override
  {
    double tx = 0, ty = 0, a = 0, bx = 0, by = 0, ba = 0;
    const std::string g = layered_costmap_->getGlobalFrameID();
    if (g != frame_ && !find(g, frame_, tf2::TimePointZero, tx, ty, a)) {return;}
    const bool body = find(g, base_, tf2::TimePointZero, bx, by, ba);
    const auto fp = getFootprint();
    double fl = l_, fw = w_;
    for (const auto & q : fp) {fl = std::max(fl, std::abs(q.x)); fw = std::max(fw, std::abs(q.y));}
    // the footprint outline is checked cell by cell: also free the cells it only touches
    fl += 0.71 * m.getResolution(); fw += 0.71 * m.getResolution();
    const bool whole = !layered_costmap_->isRolling();     // the global costmap: the planner wants to know
    std::vector<SeenPoint> pts;
    std::vector<unsigned int> mine;
    std::lock_guard<std::mutex> lock(mu_);
    if (cells_.empty()) {return;}
    const double c = std::cos(a), s = std::sin(a), cb = std::cos(ba), sb = std::sin(ba);
    for (int j = 0; j < N; ++j) {
      for (int i = 0; i < N; ++i) {
        const Cell & q = cells_[j * N + i];
        if (q.score < mark_ || now_ - q.seen > keep_) {continue;}
        const double x = ox_ + (i + .5) * R, y = oy_ + (j + .5) * R, wx = tx + x * c - y * s, wy = ty + x * s + y * c;
        if (body) {
          const double dx = wx - bx, dy = wy - by;
          if (std::abs(dx * cb + dy * sb) < fl && std::abs(-dx * sb + dy * cb) < fw) {continue;}
        }
        unsigned int mx, my;
        if (!m.worldToMap(wx, wy, mx, my)) {continue;}
        if (whole) {
          pts.push_back({wx, wy, now_ - q.seen > old_ && (!body || std::hypot(wx - bx, wy - by) > near_)});
          if (m.getCost(mx, my) != nav2_costmap_2d::LETHAL_OBSTACLE) {mine.push_back(m.getIndex(mx, my));}
        }
        m.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    if (whole) {
      SeenObjects::get().set(std::move(pts), std::move(mine), m.getSizeInCellsX(), m.getSizeInCellsY(), m.getOriginX(), m.getOriginY());
    }
  }

private:
  static constexpr int N = 640;        // 16 x 16 m
  static constexpr double R = 0.025;
  struct Cell {float score{0}; int mark{0}; double seen{-1e9};};

  bool find(const std::string & to, const std::string & from, const tf2::TimePoint & t, double & x, double & y, double & a)
  {
    try {
      const auto q = tf_->lookupTransform(to, from, t, tf2::durationFromSec(t == tf2::TimePointZero ? 0.0 : 0.1)).transform;
      x = q.translation.x; y = q.translation.y;
      a = std::atan2(2 * (q.rotation.w * q.rotation.z + q.rotation.x * q.rotation.y), 1 - 2 * (q.rotation.y * q.rotation.y + q.rotation.z * q.rotation.z));
      return true;
    } catch (const std::exception &) {return false;}
  }

  void scan(const sensor_msgs::msg::LaserScan & m)
  {
    const tf2::TimePoint t{std::chrono::nanoseconds(rclcpp::Time(m.header.stamp).nanoseconds())};
    double x, y, a, bx, by, ba;
    if (!find(frame_, m.header.frame_id, t, x, y, a) || !find(frame_, base_, t, bx, by, ba)) {return;}
    std::lock_guard<std::mutex> lock(mu_);
    now_ = rclcpp::Time(m.header.stamp).seconds();
    if (cells_.empty() || std::abs(bx - ox_ - N * R / 2) > 4 || std::abs(by - oy_ - N * R / 2) > 4) {
      cells_.assign(N * N, Cell());
      ox_ = bx - N * R / 2; oy_ = by - N * R / 2;
    }
    ++id_;
    const auto at = [&](double u, double v) -> Cell * {
        const int i = std::floor((u - ox_) / R), j = std::floor((v - oy_) / R);
        return i < 0 || j < 0 || i >= N || j >= N ? nullptr : &cells_[j * N + i];
      };
    const size_t n = m.ranges.size();
    // hits first: a cell hit in this scan is not also counted as free
    for (size_t k = 0; k < n; ++k) {
      const double r = m.ranges[k], h = a + m.angle_min + k * m.angle_increment;
      if (!std::isfinite(r) || r < 0.05 || r > range_) {continue;}
      Cell * q = at(x + r * std::cos(h), y + r * std::sin(h));
      if (q && q->mark != id_) {q->mark = id_; q->score = std::min(cap_, q->score + hit_); q->seen = now_;}
    }
    for (size_t k = 0; k < n; ++k) {
      const double h = a + m.angle_min + k * m.angle_increment, c = std::cos(h), s = std::sin(h);
      if (!std::isfinite(m.ranges[k]) || m.ranges[k] < 0.05) {continue;}
      // up to 5 cm before the hit, so beams grazing a wall do not wear it away
      const double e = std::min<double>(m.ranges[k] - 0.05, clear_range_);
      for (double r = 0.02; r < e; r += R * 0.9) {
        Cell * q = at(x + r * c, y + r * s);
        if (q && q->mark != id_) {q->mark = id_; q->score = std::max(0.0, q->score - miss_);}
      }
    }
    // nothing can be where the body is
    const double cb = std::cos(ba), sb = std::sin(ba);
    for (double u = -l_; u <= l_; u += R * 0.7) {
      for (double v = -w_; v <= w_; v += R * 0.7) {
        if (Cell * q = at(bx + u * cb - v * sb, by + u * sb + v * cb)) {q->score = 0;}
      }
    }
  }

  std::string frame_, base_;
  double hit_, miss_, cap_, mark_, range_, clear_range_, keep_, old_, near_, l_, w_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  std::mutex mu_;
  std::vector<Cell> cells_;
  double ox_{0}, oy_{0}, now_{0};
  int id_{0};
};
}  // namespace tiv_nav
PLUGINLIB_EXPORT_CLASS(tiv_nav::MemoryLayer, nav2_costmap_2d::Layer)
