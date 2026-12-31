#include "scurve.h"

#include <cmath>

void SCurve::plan(double v, double a, double j) {
  j_ = j;
  tj_ = (v * j < a * a) ? std::sqrt(v / j) : a / j;
  ta_ = (v * j < a * a) ? 2 * tj_ : tj_ + v / a;
  tv_ = 1.0 / v - ta_;
  if (tv_ < 0) {  // 距離太短，到不了最高速
    tv_ = 0;
    tj_ = a / j;
    ta_ = (tj_ + std::sqrt(tj_ * tj_ + 4.0 / a)) / 2;
    if (ta_ < 2 * tj_) {  // 連最大加速度都到不了
      tj_ = std::cbrt(0.5 / j);
      ta_ = 2 * tj_;
    }
  }
  ap_ = j_ * tj_;
  vp_ = ap_ * (ta_ - tj_);
}

double SCurve::rampUp(double t) const {
  if (t < tj_) return j_ * t * t * t / 6;
  if (t < ta_ - tj_) return ap_ / 6 * (3 * t * t - 3 * tj_ * t + tj_ * tj_);
  const double r = ta_ - t;
  return vp_ * ta_ / 2 - vp_ * r + j_ * r * r * r / 6;
}

double SCurve::at(double t) const {
  const double total = duration();
  if (t <= 0) return 0;
  if (t >= total) return 1;
  if (t < ta_) return rampUp(t);
  if (t > total - ta_) return 1 - rampUp(total - t);
  return vp_ * ta_ / 2 + vp_ * (t - ta_);
}
