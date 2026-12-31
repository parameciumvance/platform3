#pragma once
#include <cstdint>

#include "sim_params.h"

enum class DriveAlarm : uint8_t { None, PositionDeviation, Overload, OverCurrent, Encoder };
const char* text(DriveAlarm a);

// 位置模式的伺服驅動器：位置迴路 P + 速度前饋、速度迴路 PI、扭矩限制，以及警報與煞車時序。
// 內部用公尺、牛頓計算（扭矩換算成螺桿推力）。
class ServoDrive {
 public:
  void configure(const SimParams& p, double load_kg);
  struct In {
    int64_t pulses;   // 這一步數到的命令脈波
    bool servo_on, alarm_reset, sto_ok;
    double q, v;      // 馬達側實際位置、速度
  };
  void step(double dt, const In& in);
  void trip(DriveAlarm a);

  double force() const { return force_; }                    // N，正 = 伸出
  double torquePercent() const { return 100 * force_ / f_rated_; }
  bool   brakeRelease() const { return brake_release_; }
  bool   torqueOn() const { return torque_on_; }
  bool   ready() const { return ready_; }
  DriveAlarm alarm() const { return alarm_; }

 private:
  double m_per_pulse_ = 1e-6, f_rated_ = 1, f_max_ = 1, kv_ = 0, ki_ = 0;
  double kpp_ = 0, ff_ = 0, cmd_tau_ = 0, trq_tau_ = 0, dev_max_ = 0, ol_tc_ = 1, db_ = 0;
  double cmd_ = 0, cmd_f_ = 0, integ_ = 0, force_ = 0, overload_ = 0, on_t_ = 0, off_t_ = 0;
  bool   servo_on_was_ = false, torque_on_ = false, brake_release_ = false, ready_ = false, ending_ = false;
  DriveAlarm alarm_ = DriveAlarm::None;
};
