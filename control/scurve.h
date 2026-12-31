#pragma once

// 靜止到靜止、限制加加速度的 S 曲線，路徑長度正規化成 0 → 1。
// 三軸共用同一條 s(t)，所以會同時起步、同時停，中途姿態也在直線上。
class SCurve {
 public:
  // v、a、j 是 s 的上限
  void   plan(double v, double a, double j);
  double at(double t) const;
  double duration() const { return 2 * ta_ + tv_; }

 private:
  double rampUp(double t) const;
  double tj_ = 0, ta_ = 0, tv_ = 0, j_ = 0, ap_ = 0, vp_ = 0;
};
