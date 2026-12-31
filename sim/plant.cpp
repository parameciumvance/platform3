#include "plant.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846, kG = 9.80665;
bool invert(const double a[3][3], double o[3][3]) {
  const double d = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                   a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                   a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
  if (std::fabs(d) < 1e-12) return false;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) {
      const int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
      o[r][c] = (a[r1][c1] * a[r2][c2] - a[r1][c2] * a[r2][c1]) / d;
    }
  return true;
}
}  // namespace

void Plant::configure(const SimParams& p) {
  p_ = p;
  const double x[3] = {p.x1_mm, p.x2_mm, p.x3_mm}, y[3] = {p.y1_mm, p.y2_mm, p.y3_mm};
  kin_.init(x, y);
  double a[3][3];
  for (int i = 0; i < 3; ++i) { a[i][0] = 1; a[i][1] = y[i] * 1e-3; a[i][2] = -x[i] * 1e-3; }
  invert(a, b_);
  const double n_per_nm = 2 * kPi / (p.lead_mm * 1e-3);
  rotor_ = p.rotor_kgcm2 * 1e-4 * n_per_nm * n_per_nm;
  q[0] = p.start1_mm * 1e-3; q[1] = p.start2_mm * 1e-3; q[2] = p.start3_mm * 1e-3;
  rebuild();
}

void Plant::setPayload(double kg, double x_mm, double y_mm) {
  add_kg_ = kg; add_x_ = x_mm * 1e-3; add_y_ = y_mm * 1e-3;
  rebuild();
}

void Plant::rebuild() {
  // 平台座標 (z, b, a) 下的質量矩陣；點 (x, y) 的高度是 z + y*b - x*a
  const double cx = p_.cg_x_mm * 1e-3, cy = p_.cg_y_mm * 1e-3, m = p_.mass_kg, n = add_kg_;
  const double g[3][3] = {
      {m + n, m * cy + n * add_y_, -(m * cx + n * add_x_)},
      {m * cy + n * add_y_, p_.ixx + m * cy * cy + n * add_y_ * add_y_, -(m * cx * cy + n * add_x_ * add_y_)},
      {-(m * cx + n * add_x_), -(m * cx * cy + n * add_x_ * add_y_), p_.iyy + m * cx * cx + n * add_x_ * add_x_}};
  for (int i = 0; i < 3; ++i) {
    grav_[i] = 0;
    for (int r = 0; r < 3; ++r) grav_[i] -= kG * b_[r][i] * g[0][r];
    for (int j = 0; j < 3; ++j) {
      double s = 0;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) s += b_[r][i] * g[r][c] * b_[c][j];
      m_[i][j] = s + (i == j ? rotor_ : 0);
    }
  }
  invert(m_, minv_);
}

void Plant::step(double dt, const double force[kN], const double hold[kN]) {
  double f[kN];
  const double top = p_.stroke_mm * 1e-3;
  for (int i = 0; i < kN; ++i) {
    // 硬擋塊只能推，不能拉
    contact[i] = 0;
    if (q[i] < 0)   contact[i] = std::max(0.0, -p_.stop_stiffness * q[i] - p_.stop_damping * v[i]);
    if (q[i] > top) contact[i] = std::min(0.0, -p_.stop_stiffness * (q[i] - top) - p_.stop_damping * v[i]);
    f[i] = force[i] + grav_[i] + contact[i] - p_.viscous * v[i];
  }
  for (int i = 0; i < kN; ++i)
    for (int j = 0; j < kN; ++j) v[i] += minv_[i][j] * f[j] * dt;

  // 庫倫摩擦與煞車：衝量最多讓速度歸零，不會把軸往回推。三軸耦合，所以疊代幾次
  double p[kN] = {};
  for (int it = 0; it < 8; ++it)
    for (int i = 0; i < kN; ++i) {
      const double lim = hold[i] * dt;
      const double want = std::clamp(p[i] - v[i] / minv_[i][i], -lim, lim);
      const double d = want - p[i];
      p[i] = want;
      for (int j = 0; j < kN; ++j) v[j] += minv_[j][i] * d;
    }
  for (int i = 0; i < kN; ++i) q[i] += v[i] * dt;
}

Pose Plant::pose() const {
  const double mm[3] = {q[0] * 1e3, q[1] * 1e3, q[2] * 1e3};
  return kin_.forward(mm);
}
