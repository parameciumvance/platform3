#pragma once
// 把 FPGA、接線、驅動器、機構、安全迴路接在一起，並提供故障注入。
#include <functional>
#include <string>
#include <vector>

#include "fpga_model.h"
#include "plant.h"
#include "rng.h"
#include "servo_drive.h"
#include "sim_params.h"

class World {
 public:
  static constexpr int    kN = regs::kAxes;
  static constexpr double kStep = 1e-3 / FpgaModel::kStepsPerMs;  // 50 µs

  explicit World(const SimParams& p);

  FpgaModel& fpga() { return fpga_; }
  void   setArm(std::function<void()> tick) { arm_tick_ = std::move(tick); }
  void   step();
  double time() const { return static_cast<double>(steps_) * kStep; }

  // 故障注入。格式錯誤時回傳 false，err 說明原因
  bool inject(const std::string& cmd, std::string& err);
  static const char* help();

  // ---- 真實狀態（控制程式看不到，給測試和畫面用）----
  double positionMm(int i) const { return plant_.q[i] * 1e3; }
  double velocity(int i) const { return plant_.v[i] * 1e3; }
  double contactN(int i) const { return plant_.contact[i]; }
  double torquePercent(int i) const { return drive_[i].torquePercent(); }
  bool   torqueOn(int i) const { return drive_[i].torqueOn(); }
  bool   brakeClosed(int i) const { return brake_closed_[i]; }
  DriveAlarm alarm(int i) const { return drive_[i].alarm(); }
  Pose   pose() const { return plant_.pose(); }
  double homeSensorMm(int i) const { return p_.home_sensor_mm + f_.home_shift[i]; }
  bool   relayClosed() const { return sto_ok_; }
  bool   outputsOn() const { return out_on_; }
  uint64_t glitches() const { return glitches_; }
  const SimParams& params() const { return p_; }

  // 注入中、會一直持續到解除的故障
  struct Faults {
    bool   limit_stuck[kN][2] = {}, limit_cut[kN][2] = {}, home_dead[kN] = {}, enc_cut[kN] = {};
    double home_shift[kN] = {}, jam[kN] = {}, brake_ratio[kN] = {1, 1, 1}, payload_kg = 0;
    bool   estop = false, power24_off = false, arm_dead = false, fpga_off = false;
  };
  const Faults& faults() const { return f_; }
  bool armRunning() const { return !f_.arm_dead && time() >= arm_stall_until_; }  // 沒有被注入成卡住或當掉
  bool emiActive(int axis) const;

 private:
  enum LineGroup : uint8_t { kPulse = 1, kEnc = 2, kDi = 4 };
  struct Emi { int axis_mask; uint8_t lines; double rate, w0, w1, until; };

  void     addGlitches(GlitchList pulse[kN], GlitchList enc[kN]);
  void     safety();
  uint32_t sensors();

  SimParams  p_;
  Rng        rng_;
  FpgaModel  fpga_;
  PulseInput pulse_in_[kN];
  ServoDrive drive_[kN];
  Plant      plant_;
  std::function<void()> arm_tick_;

  int64_t steps_ = 0;
  double  boot_at_, next_arm_ = 0.3e-3, arm_stall_until_ = 0;
  double  wave_seen_ = -1;
  bool    out_on_ = false;

  // 安全迴路
  bool   sto_ok_ = true, brake_supply_ = true;
  double estop_t_ = 0;
  bool   brake_closed_[kN] = {true, true, true};
  double brake_t_[kN] = {};

  // 感測器：[軸][0 = 伸出極限, 1 = 縮回極限, 2 = 原點]
  struct Switch { bool on = false; double bounce_until = 0; } sw_[kN][3];
  double di_glitch_until_[kN][4] = {};

  // 注入中的故障
  std::vector<Emi> emi_;
  Faults   f_;
  uint64_t glitches_ = 0;
};
