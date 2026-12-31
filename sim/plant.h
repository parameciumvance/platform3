#pragma once
#include "../control/kinematics.h"
#include "sim_params.h"

// 三支電動缸 + 剛體平台的動力學。平台把三軸的慣量耦合在一起，
// 所以一支缸撞到端點時，另外兩支也會感受到。
class Plant {
 public:
  static constexpr int kN = 3;
  void configure(const SimParams& p);
  // hold[i]：煞車等摩擦元件能提供的最大保持力
  void step(double dt, const double force[kN], const double hold[kN]);
  void setPayload(double kg, double x_mm, double y_mm);
  double axisMass(int i) const { return m_[i][i] - rotor_; }  // 單軸感受到的負載質量

  double q[kN] = {}, v[kN] = {};        // m、m/s
  double contact[kN] = {};              // 硬擋塊反力 N：正 = 縮回端往上推，負 = 伸出端往下壓
  Pose   pose() const;                  // mm、rad

 private:
  void rebuild();
  SimParams p_;
  Kinematics kin_;
  double add_kg_ = 0, add_x_ = 0, add_y_ = 0;
  double b_[kN][kN] = {};               // [z, b, a] = B q
  double m_[kN][kN] = {}, minv_[kN][kN] = {}, grav_[kN] = {}, rotor_ = 0;
};
