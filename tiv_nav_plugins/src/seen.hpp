// What the memory layer drew into the global costmap, in finer cells than the room map has. The planner uses these points
// instead of the 5 cm cells, else a gap of 52 cm looks closed for a body of 44 cm. "old": not seen for some seconds and not near the robot.
#pragma once
#include <mutex>
#include <vector>
namespace tiv_nav
{
struct SeenPoint {double x, y; bool old;};
class SeenObjects
{
public:
  static SeenObjects & get() {static SeenObjects s; return s;}
  void set(std::vector<SeenPoint> && p, std::vector<unsigned int> && cells, int w, int h, double ox, double oy)
  {
    std::lock_guard<std::mutex> l(m_);
    p_ = std::move(p); c_ = std::move(cells); w_ = w; h_ = h; ox_ = ox; oy_ = oy;
  }
  // false when nothing was drawn for exactly this grid: then only the costmap counts
  bool read(int w, int h, double ox, double oy, std::vector<SeenPoint> & p, std::vector<unsigned int> & cells)
  {
    std::lock_guard<std::mutex> l(m_);
    if (w != w_ || h != h_ || ox != ox_ || oy != oy_) {return false;}
    p = p_; cells = c_;
    return true;
  }

private:
  std::mutex m_;
  std::vector<SeenPoint> p_;
  std::vector<unsigned int> c_;
  int w_{0}, h_{0};
  double ox_{0}, oy_{0};
};
}  // namespace tiv_nav
