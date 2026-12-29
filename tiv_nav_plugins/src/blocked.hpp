// The controller sees the objects right beside the robot in finer cells than the planner. When it finds no room for a
// planned move it notes it here (both plugins live in this library) and the planner looks for a way without that move.
#pragma once
#include <chrono>
#include <cmath>
#include <mutex>
#include <vector>
namespace tiv_nav
{
struct Blocked {double x, y, a; int dir, sign; std::chrono::steady_clock::time_point t;};   // dir 1 forward, -1 reverse, 0 turn with sign
class BlockedMoves
{
public:
  static BlockedMoves & get() {static BlockedMoves b; return b;}
  void add(double x, double y, double a, int dir, int sign)
  {
    std::lock_guard<std::mutex> l(m_);
    const auto t = std::chrono::steady_clock::now();
    for (auto & b : v_) {
      if (b.dir == dir && b.sign == sign && std::hypot(b.x - x, b.y - y) < 0.03 && std::abs(std::remainder(b.a - a, 2 * M_PI)) < 0.07 &&
        t - b.t < std::chrono::seconds(15)) {return;}
    }
    v_.push_back({x, y, a, dir, sign, t});
  }
  std::vector<Blocked> recent()
  {
    std::lock_guard<std::mutex> l(m_);
    const auto t = std::chrono::steady_clock::now();
    std::vector<Blocked> r;
    for (const auto & b : v_) {if (t - b.t < std::chrono::seconds(15)) {r.push_back(b);}}
    v_ = r;
    return r;
  }

private:
  std::mutex m_;
  std::vector<Blocked> v_;
};
}  // namespace tiv_nav
