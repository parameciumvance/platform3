#pragma once

struct Pose {
  double z = 0;      // mm，平台中心高度（三支缸伸出量的基準）
  double roll = 0;   // rad，繞 X 軸
  double pitch = 0;  // rad，繞 Y 軸
};

// 三支垂直缸撐一片平台，姿態用 R = Ry(pitch) * Rx(roll)。
// 缸保持垂直、忽略上端點的水平位移；換成你的機構時，改這個類別就好。
class Kinematics {
 public:
  bool init(const double x[3], const double y[3]);  // 三點共線會回傳 false
  void inverse(const Pose& pose, double q[3]) const;
  Pose forward(const double q[3]) const;
  static double tilt(const Pose& pose);             // 平台法線與鉛直線的夾角，rad

 private:
  double x_[3] = {}, y_[3] = {}, inv_[3][3] = {};
};
