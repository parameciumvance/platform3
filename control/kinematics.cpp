#include "kinematics.h"

#include <algorithm>
#include <cmath>

bool Kinematics::init(const double x[3], const double y[3]) {
  double a[3][3];
  for (int i = 0; i < 3; ++i) {
    x_[i] = x[i];
    y_[i] = y[i];
    a[i][0] = 1; a[i][1] = y[i]; a[i][2] = -x[i];
  }
  const double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                     a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                     a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
  if (std::fabs(det) < 1.0) return false;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) {
      const int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
      inv_[r][c] = (a[r1][c1] * a[r2][c2] - a[r1][c2] * a[r2][c1]) / det;
    }
  return true;
}

void Kinematics::inverse(const Pose& p, double q[3]) const {
  const double sp = std::sin(p.pitch), cpsr = std::cos(p.pitch) * std::sin(p.roll);
  for (int i = 0; i < 3; ++i) q[i] = p.z + y_[i] * cpsr - x_[i] * sp;
}

Pose Kinematics::forward(const double q[3]) const {
  double u[3];
  for (int r = 0; r < 3; ++r) u[r] = inv_[r][0] * q[0] + inv_[r][1] * q[1] + inv_[r][2] * q[2];
  Pose p;
  p.z = u[0];
  p.pitch = std::asin(std::clamp(u[2], -1.0, 1.0));
  p.roll = std::asin(std::clamp(u[1] / std::cos(p.pitch), -1.0, 1.0));
  return p;
}

double Kinematics::tilt(const Pose& p) {
  return std::acos(std::clamp(std::cos(p.pitch) * std::cos(p.roll), -1.0, 1.0));
}
