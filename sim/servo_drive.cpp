#include "servo_drive.h"

#include <algorithm>
#include <cmath>

namespace { constexpr double kPi = 3.14159265358979323846; }

void ServoDrive::configure(const SimParams& p, double load_kg) {
  const double n_per_nm = 2 * kPi / (p.lead_mm * 1e-3);
  m_per_pulse_ = p.lead_mm * 1e-3 / p.counts_per_rev;
  f_rated_ = p.rated_nm * n_per_nm;
  f_max_ = p.peak_nm * n_per_nm;
  const double w = 2 * kPi * p.vel_bw_hz;
  const double rotor_kg = p.rotor_kgcm2 * 1e-4 * n_per_nm * n_per_nm;
  kv_ = (load_kg + rotor_kg) * w;  // 相當於自動調機後的慣量比
  ki_ = kv_ * w / 5;
  kpp_ = p.kpp;
  ff_ = p.feedforward;
  cmd_tau_ = std::max(p.cmd_filter_ms * 1e-3, 1e-4);
  trq_tau_ = std::max(p.torque_lag_ms * 1e-3, 5e-5);
  dev_max_ = p.dev_alarm_mm * 1e-3;
  ol_tc_ = p.overload_s * (9 - 1.2);
  db_ = p.dynamic_brake;
}

void ServoDrive::trip(DriveAlarm a) {
  if (alarm_ == DriveAlarm::None) alarm_ = a;
}

void ServoDrive::step(double dt, const In& in) {
  // ---- 激磁與煞車時序 ----
  if (in.alarm_reset && !in.servo_on) { alarm_ = DriveAlarm::None; overload_ = 0; }
  const bool fault = alarm_ != DriveAlarm::None || !in.sto_ok;
  if (in.servo_on && !servo_on_was_ && !fault) {
    torque_on_ = true;
    ending_ = false;
    on_t_ = 0;
    cmd_ = cmd_f_ = in.q;  // 激磁瞬間以目前位置為命令
    integ_ = force_ = 0;
  }
  servo_on_was_ = in.servo_on;
  if (torque_on_ && !in.servo_on && !ending_) { ending_ = true; off_t_ = 0; }
  if (fault) torque_on_ = ending_ = false;  // 警報或 STO：立刻沒有扭矩
  if (ending_) {
    off_t_ += dt;
    if (off_t_ > 0.08) torque_on_ = ending_ = false;  // 先夾煞車，80 ms 後才斷扭矩
  }
  on_t_ += dt;
  brake_release_ = torque_on_ && !ending_ && on_t_ > 0.01;
  ready_ = brake_release_ && on_t_ > 0.12;

  cmd_ += static_cast<double>(in.pulses) * m_per_pulse_;
  if (!torque_on_) {
    force_ = -db_ * in.v;  // 只剩動態煞車的阻力
    integ_ = 0;
    cmd_ = cmd_f_ = in.q;
    return;
  }

  // ---- 控制迴路 ----
  const double v_cmd = (cmd_ - cmd_f_) / cmd_tau_;
  cmd_f_ += v_cmd * dt;
  const double v_ref = kpp_ * (cmd_f_ - in.q) + ff_ * v_cmd;
  const double dv = v_ref - in.v;
  const double want = kv_ * dv + integ_;
  const double limited = std::clamp(want, -f_max_, f_max_);
  if (want == limited || dv * want < 0) integ_ += ki_ * dv * dt;  // 飽和時不再累加
  force_ += (limited - force_) * std::min(1.0, dt / trq_tau_);

  // ---- 保護 ----
  const double load = force_ / f_rated_;
  overload_ = std::max(0.0, overload_ + (load * load - 1.2) * dt / ol_tc_);
  if (overload_ > 1) trip(DriveAlarm::Overload);
  if (std::fabs(cmd_ - in.q) > dev_max_) trip(DriveAlarm::PositionDeviation);
}

const char* text(DriveAlarm a) {
  static const char* const n[] = {"正常", "位置偏差過大", "過負載", "過電流", "編碼器異常"};
  return n[static_cast<int>(a)];
}
