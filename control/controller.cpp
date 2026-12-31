#include "controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180;
constexpr double kDt = 1e-3;

Pose lerp(const Pose& a, const Pose& b, double s) {
  return {a.z + (b.z - a.z) * s, a.roll + (b.roll - a.roll) * s, a.pitch + (b.pitch - a.pitch) * s};
}
// 差值折回 ±period/2
int32_t wrap(int32_t d, int32_t period) {
  d %= period;
  if (d > period / 2) d -= period;
  if (d < -period / 2) d += period;
  return d;
}
// 這些故障之後，計數不能再當成可信的位置，必須重新歸零
bool losesReference(Fault f) {
  return f == Fault::FollowError || f == Fault::LimitSwitch || f == Fault::Stall ||
         f == Fault::EncoderNoise || f == Fault::EncoderDrift || f == Fault::HomeFail ||
         f == Fault::FpgaLost;
}
}  // namespace

// ---------------------------------------------------------------- 主迴圈

Controller::Controller(FpgaBus& bus, const ControlParams& params)
    : bus_(bus), p_(params), cpm_(params.countsPerMm()) {
  const double x[3] = {p_.x1_mm, p_.x2_mm, p_.x3_mm}, y[3] = {p_.y1_mm, p_.y2_mm, p_.y3_mm};
  kin_.init(x, y);  // 共線等設定錯誤由 checkParams() 事先擋掉
}

void Controller::tick() {
  ++tick_;
  if (boot()) {
    readInputs();
    bus_.wr(regs::HEARTBEAT, tick_);
    handleCommands();
    monitor();
    runState();
    feed();
  }
  publish();
}

bool Controller::boot() {
  const bool present = bus_.rd(regs::ID) == regs::kId;
  if (state_ != State::Boot) {
    if (!present) {  // 執行中掉設定：輸出已由 I/O 子板的方波電路關掉
      raise(Fault::FpgaLost, -1, 0);
      feeding_ = servo_on_ = false;
      setState(State::Boot);
    }
    return present;
  }
  if (!present) return false;
  bus_.wr(regs::WDT_MS, static_cast<uint32_t>(p_.wdt_ms));
  bus_.wr(regs::STOP_MS, static_cast<uint32_t>(p_.stop_ms));
  bus_.wr(regs::DI_FILT_US, static_cast<uint32_t>(p_.di_filter_us));
  bus_.wr(regs::ENC_FILT_CK, static_cast<uint32_t>(p_.enc_filter_ck));
  bus_.wr(regs::Z_FILT_CK, static_cast<uint32_t>(p_.z_filter_ck));
  bus_.wr(regs::STEP_HIGH_CK, static_cast<uint32_t>(p_.step_high_ck));
  bus_.wr(regs::DIR_SETUP_CK, static_cast<uint32_t>(p_.dir_setup_ck));
  for (int i = 0; i < kN; ++i)
    bus_.wr(regs::axis(i, regs::FE_LIMIT), static_cast<uint32_t>(p_.fe_limit_mm * cpm_));
  bus_.wr(regs::DO, 0);
  bus_.wr(regs::HEARTBEAT, tick_);
  setCtrl(regs::kCtrlOutEn);
  bus_.wr(regs::FAULT, 0xFFFFFFFF);  // 上一次執行留下的故障
  fault_ = Fault::None;
  fault_axis_ = -1;
  setState(State::Disabled);
  return true;
}

void Controller::readInputs() {
  bus_.wr(regs::SNAP, 1);  // 三軸在同一瞬間鎖存
  status_ = bus_.rd(regs::STATUS);
  fpga_fault_ = bus_.rd(regs::FAULT);
  fifo_ = bus_.rd(regs::FIFO_LEVEL);
  di_ = bus_.rd(regs::DI);
  di_rej_ = bus_.rd(regs::DI_REJ);
  const uint32_t slot = tick_ % kVelWindow;
  hist_valid_ = std::min<uint32_t>(hist_valid_ + 1, kVelWindow + 1);
  for (int i = 0; i < kN; ++i) {
    AxisIn& a = in_[i];
    a.cmd = static_cast<int32_t>(bus_.rd(regs::axis(i, regs::CMD)));
    a.enc = static_cast<int32_t>(bus_.rd(regs::axis(i, regs::ENC)));
    a.z_latch = static_cast<int32_t>(bus_.rd(regs::axis(i, regs::Z_LATCH)));
    a.z_count = bus_.rd(regs::axis(i, regs::Z_COUNT));
    a.home_latch = static_cast<int32_t>(bus_.rd(regs::axis(i, regs::HOME_LATCH)));
    a.home_count = bus_.rd(regs::axis(i, regs::HOME_COUNT));
    a.enc_err = bus_.rd(regs::axis(i, regs::ENC_ERR));
    a.enc_rej = bus_.rd(regs::axis(i, regs::ENC_REJ));
    a.enc_rev = bus_.rd(regs::axis(i, regs::ENC_REV));
    const double per_s = 1000.0 / kVelWindow / cpm_;
    const bool full = hist_valid_ > kVelWindow;
    vel_cmd_[i] = full ? (a.cmd - hist_cmd_[slot][i]) * per_s : 0;
    vel_enc_[i] = full ? (a.enc - hist_enc_[slot][i]) * per_s : 0;
    hist_cmd_[slot][i] = a.cmd;
    hist_enc_[slot][i] = a.enc;
  }
}

void Controller::feed() {
  if (!feeding_) return;
  // 補到固定筆數，而不是每次推一筆：ARM 與 FPGA 的時脈不同源，
  // 各走各的 1 ms，久了 FIFO 會慢慢滿或慢慢空。
  for (int room = p_.fifo_target - static_cast<int>(fifo_); room > 0; --room) {
    advance();
    for (int i = 0; i < kN; ++i) {
      const int64_t q32 = std::llround(toCounts(i, axis_mm_[i]) * 4294967296.0);
      bus_.wr(regs::axis(i, regs::TGT_INT), static_cast<uint32_t>(q32 >> 32));
      bus_.wr(regs::axis(i, regs::TGT_FRAC), static_cast<uint32_t>(q32));
    }
    bus_.wr(regs::FIFO_PUSH, 1);
  }
  if (!(ctrl_ & regs::kCtrlRun)) setCtrl(ctrl_ | regs::kCtrlRun);  // 有資料了才開始
}

// ---------------------------------------------------------------- 監控與故障

void Controller::monitor() {
  // 伺服關著卻在動：煞車沒夾住
  if (!servo_on_ && state_ != State::Enabling) {
    for (int i = 0; i < kN; ++i) {
      slip_ms_[i] = std::fabs(vel_enc_[i]) > 1.0 ? slip_ms_[i] + 1 : 0;
      if (slip_ms_[i] == 150) warn(Event::WarnBrakeSlip, i, vel_enc_[i]);
    }
  }
  if (!feeding_ || state_ == State::Fault) return;

  const uint32_t motion = status_ & regs::kStatusStateMask;
  if (motion == regs::kStopping || motion == regs::kHalted) { raiseFromFpga(); return; }

  for (int i = 0; i < kN; ++i) {
    const AxisIn& a = in_[i];

    // 命令在走、編碼器沒動：撞到端點、卡住，或編碼器斷線
    const bool stuck = std::fabs(vel_cmd_[i]) > p_.stall_v_min &&
                       std::fabs(vel_enc_[i]) < 0.1 * std::fabs(vel_cmd_[i]);
    stall_ms_[i] = stuck ? stall_ms_[i] + 1 : 0;
    if (stall_ms_[i] >= p_.stall_ms) { raise(Fault::Stall, i, toMm(i, a.enc)); return; }

    // 編碼器線的雜訊量。慢速或靜止時機構本來就會來回抖一格，所以只看移動中
    if (tick_ % 20 == 0) {
      const uint32_t now = a.enc_err + a.enc_rev;
      const int n = std::fabs(vel_cmd_[i]) > p_.stall_v_min ? static_cast<int>(now - noise_mark_[i]) : 0;
      noise_mark_[i] = now;
      if (n >= p_.enc_noise_fault) { raise(Fault::EncoderNoise, i, n); return; }
      if (n >= p_.enc_noise_warn) warn(Event::WarnEncoderNoise, i, n);
    }

    // 跟隨誤差和速度成正比，所以上限跟著速度走，比 FPGA 的固定上限早發現問題
    const double fe = (a.cmd - a.enc) / cpm_;
    if (std::fabs(fe) > p_.fe_base_mm + p_.fe_per_speed_ms * 1e-3 * std::fabs(vel_cmd_[i])) {
      // 最近 5 ms 走不到命令的一半，就當成撞到或卡住；擋塊會被壓縮，所以不會完全不動
      const int32_t was = hist_enc_[(tick_ + kVelWindow - 5) % kVelWindow][i];
      const bool still = std::fabs((a.enc - was) / cpm_ / 5e-3) < 0.5 * std::fabs(vel_cmd_[i]);
      raise(still ? Fault::Stall : Fault::FollowError, i, still ? toMm(i, a.enc) : fe);
      return;
    }

    // Z 相每轉一次、位置固定，計數對不上就是編碼器計數跑掉。
    // Z 線自己也會有毛刺，所以要同一個偏差出現兩次才算，而且中間軸要離開過；
    // 靜止時的毛刺每次都落在同一點，不能當成兩次。
    if (homed_) {
      ZCheck& z = z_[i];
      const int32_t window = p_.counts_per_rev * 3 / 100;
      if (z.pending && std::abs(a.enc - z.at) > 2 * window) z.left = true;
      if (a.z_count != z.seen) {
        z.seen = a.z_count;
        const int32_t r = wrap(a.z_latch - z.ref, p_.counts_per_rev);
        if (std::abs(r) <= 2) {
          z.pending = false;
        } else if (std::abs(r) <= window) {  // 差更多的一定是毛刺，不理會
          if (z.pending && z.left && r * z.r > 0 && std::abs(r - z.r) <= std::max(3, std::abs(r) / 2)) {
            const double mm = r / cpm_;
            if (std::fabs(mm) > p_.enc_drift_fault) { raise(Fault::EncoderDrift, i, mm); return; }
            if (std::fabs(mm - z.warned) > p_.enc_drift_warn) {
              z.warned = mm;
              warn(Event::WarnEncoderDrift, i, mm);
            }
          }
          z.pending = true;
          z.left = false;
          z.r = r;
          z.at = a.z_latch;
        }
      }
    }

    // 停穩後命令和編碼器還有差：脈波線上多了或少了脈波
    if (gen_ == Gen::Hold && settle_ == 0 && tick_ - state_tick_ > 300 &&
        (state_ == State::Ready || state_ == State::Idle)) {
      const double mm = (a.enc - a.cmd) / cpm_;
      if (std::fabs(mm) > p_.pulse_drift_fault) { raise(Fault::PulseDrift, i, mm); return; }
      if (std::fabs(mm - warned_pulse_[i]) > p_.pulse_drift_warn) {
        warned_pulse_[i] = mm;
        warn(Event::WarnPulseDrift, i, mm);
      }
    }
  }

  if (homed_) {
    double q[kN];
    for (int i = 0; i < kN; ++i) q[i] = toMm(i, in_[i].enc);
    const double tilt = Kinematics::tilt(kin_.forward(q)) / kDeg;
    if (tilt > p_.tilt_max_deg + 1.0) raise(Fault::Tilt, -1, tilt);
  }
}

void Controller::raiseFromFpga() {
  const uint32_t f = bus_.rd(regs::FAULT_FIRST);
  auto axisOf = [f](uint32_t bit0) {
    for (int i = 0; i < kN; ++i) if (f & (bit0 << i)) return i;
    return -1;
  };
  int a;
  if (f & regs::kFaultEstop) return raise(Fault::EStop, -1, 0);
  if ((a = axisOf(regs::kFaultAlarm0)) >= 0) return raise(Fault::DriveAlarm, a, 0);
  if ((a = axisOf(regs::kFaultLimit0)) >= 0)
    return raise(state_ == State::Homing ? Fault::HomeFail : Fault::LimitSwitch, a, toMm(a, in_[a].enc));
  if ((a = axisOf(regs::kFaultFollow0)) >= 0)
    return raise(Fault::FollowError, a, (in_[a].cmd - in_[a].enc) / cpm_);
  if (f & regs::kFaultWatchdog) return raise(Fault::Watchdog, -1, 0);
  raise(Fault::Underrun, -1, 0);
}

void Controller::raise(Fault f, int axis, double value) {
  if (state_ == State::Fault) return;
  fault_ = f;
  fault_axis_ = axis;
  if (losesReference(f)) homed_ = false;
  // FPGA 自己發現的故障已經在減速；ARM 發現的要叫它停
  if (feeding_ && f != Fault::FpgaLost) setCtrl(ctrl_ | regs::kCtrlStop);
  ctrl_ &= ~static_cast<uint32_t>(regs::kCtrlStop);
  // 撞到東西的那一軸不等其他軸停好，立刻夾煞車關伺服，不要繼續用滿扭矩頂著
  if (f == Fault::Stall && servo_on_) setServo(true, axis);
  feeding_ = false;
  gen_ = Gen::Hold;
  servo_dropped_ = false;
  reset_ticks_ = 0;
  emit(Event::FaultRaised, static_cast<int>(f), axis, value);
  setState(State::Fault);
}

void Controller::faultStep() {
  const uint32_t age = tick_ - state_tick_;
  const uint32_t motion = status_ & regs::kStatusStateMask;
  if (!servo_dropped_) {
    // 等 FPGA 帶三軸停穩，再關伺服讓煞車夾住
    const bool stopped = motion == regs::kHalted || motion == regs::kIdle;
    if ((stopped && age > 30) || age > 500) {
      setServo(false);
      servo_dropped_ = true;
    }
    return;
  }
  if (reset_ticks_ == 0) return;
  if (reset_ticks_ == 1) {
    uint32_t bits = 0;
    for (int i = 0; i < kN; ++i) bits |= regs::doAlarmReset(i);
    bus_.wr(regs::DO, bits);
  } else if (reset_ticks_ == 100) {
    bus_.wr(regs::DO, 0);
    setCtrl(regs::kCtrlOutEn);  // 收掉 RUN，FPGA 才會離開 HALTED
    bus_.wr(regs::FAULT, 0xFFFFFFFF);
  } else if (reset_ticks_ == 150) {
    reset_ticks_ = 0;
    for (int i = 0; i < kN; ++i)
      if (!di(i, regs::kDiAlarmOk)) { emit(Event::ResetBlocked, 0, i, 0); return; }
    fault_ = Fault::None;
    fault_axis_ = -1;
    setState(State::Disabled);
    return;
  }
  ++reset_ticks_;
}

// ---------------------------------------------------------------- 狀態機

void Controller::runState() {
  if (settle_ > 0 && gen_ == Gen::Hold) --settle_;
  switch (state_) {
    case State::Idle:  // 歸零中途按停止，減速完才算停住
      if (gen_ == Gen::Jog && std::all_of(jog_v_, jog_v_ + kN, [](double v) { return v == 0; })) gen_ = Gen::Hold;
      break;
    case State::Enabling: enablingStep(); break;
    case State::Homing:   homingStep(); break;
    case State::Fault:    faultStep(); break;
    case State::Moving:
    case State::Stopping:
      if (gen_ == Gen::Hold && settle_ == 0) setState(State::Ready);
      break;
    case State::Disabling:
      if (tick_ - state_tick_ == 250) {  // 等煞車夾住、驅動器斷扭矩
        feeding_ = false;
        setCtrl(regs::kCtrlOutEn);
        setState(State::Disabled);
      }
      break;
    default: break;
  }
}

void Controller::enablingStep() {
  const uint32_t age = tick_ - state_tick_;
  if (!(di_ & regs::kDiEstopOk)) return raise(Fault::EStop, -1, 0);
  for (int i = 0; i < kN; ++i)
    if (!di(i, regs::kDiAlarmOk)) return raise(Fault::DriveAlarm, i, 0);
  if (!allDi(regs::kDiReady)) {
    if (age > 1500) raise(Fault::EnableTimeout, -1, 0);
    return;
  }
  hist_valid_ = 0;
  feeding_ = true;
  setState(homed_ ? State::Ready : State::Idle);
}

void Controller::homingStep() {
  if (tick_ - state_tick_ > p_.home_timeout_s * 1000) return raise(Fault::HomeFail, -1, 0);
  bool done = true;
  for (int i = 0; i < kN; ++i) {
    HomeAxis& h = home_[i];
    const AxisIn& a = in_[i];
    const bool on = di(i, regs::kDiHome);
    switch (h.phase) {
      case 0:  // 往縮回端找感測器
        jog_goal_[i] = on ? 0 : -p_.home_fast;
        if (on && jog_v_[i] == 0) { h.wait = 60; h.phase = 1; }
        break;
      case 1:  // 停穩
        if (--h.wait == 0) { jog_goal_[i] = p_.home_slow; h.phase = 2; }
        break;
      case 2:  // 慢速退出感測器，邊緣位置由 FPGA 鎖存
        if (!on) { h.edge = a.home_latch; h.z_count = a.z_count; h.phase = 3; }
        break;
      case 3:  // 下一個 Z 相就是原點
        if (a.z_count != h.z_count) {
          h.z = a.z_latch;
          jog_goal_[i] = 0;
          h.wait = 100;
          h.phase = 4;
          const double gap = (h.z - h.edge) / cpm_;
          emit(Event::AxisHomed, 0, i, gap);
          // 感測器邊緣太靠近 Z 相時，溫度或磨耗的小變化就會跳掉一整圈
          if (gap < 0.05 * p_.lead_mm || gap > 0.95 * p_.lead_mm) warn(Event::WarnHomeNearZ, i, gap);
        }
        break;
      case 4:
        if (jog_v_[i] == 0 && --h.wait == 0) h.phase = 5;
        break;
      default: break;
    }
    done = done && h.phase == 5;
  }
  if (!done) return;

  for (int i = 0; i < kN; ++i) {
    const double counts = toCounts(i, axis_mm_[i]);
    ref_[i] = home_[i].z - p_.home_z_mm * cpm_;  // Z 相的座標就是 home_z_mm
    axis_mm_[i] = toMm(i, counts);
    z_[i] = {};
    z_[i].ref = home_[i].z;
    z_[i].seen = in_[i].z_count;
    warned_pulse_[i] = 0;
  }
  gen_ = Gen::Hold;
  homed_ = true;
  setState(State::Ready);
}

// ---------------------------------------------------------------- 命令

bool Controller::post(const char* command) {
  Command c{};
  if (std::strlen(command) >= sizeof c.s) return false;
  std::strcpy(c.s, command);
  return commands_.push(c);
}

const char* Controller::help() {
  return "enable | disable | home | move <z mm> <roll deg> <pitch deg> | "
         "wave <z|roll|pitch> <振幅> <Hz> <週期數> | stop | speed <1-100 %> | reset";
}

void Controller::handleCommands() {
  Command c;
  while (commands_.pop(c)) {
    char verb[16] = "", dof[8] = "";
    double a = 0, b = 0, d = 0;
    if (std::sscanf(c.s, "%15s", verb) != 1) continue;
    const bool live = state_ == State::Idle || state_ == State::Ready;

    if (!std::strcmp(verb, "enable")) {
      if (state_ != State::Disabled) { reject(Reject::WrongState); continue; }
      const uint32_t need = regs::kDiEstopOk | regs::kDiSafetyOk;
      if ((di_ & need) != need || !allDi(regs::kDiAlarmOk)) { reject(Reject::InputsNotReady); continue; }
      for (int i = 0; i < kN; ++i) {  // 命令從目前位置接手，激磁時不會跳
        bus_.wr(regs::axis(i, regs::PRELOAD), static_cast<uint32_t>(in_[i].enc));
        axis_mm_[i] = toMm(i, in_[i].enc);
        jog_v_[i] = jog_goal_[i] = 0;
        stall_ms_[i] = slip_ms_[i] = 0;
        noise_mark_[i] = in_[i].enc_err + in_[i].enc_rev;
        warned_pulse_[i] = 0;
      }
      gen_ = Gen::Hold;
      settle_ = 0;
      setServo(true);
      setState(State::Enabling);
    } else if (!std::strcmp(verb, "disable")) {
      if (!live) { reject(Reject::WrongState); continue; }
      setServo(false);
      setState(State::Disabling);
    } else if (!std::strcmp(verb, "home")) {
      if (!live) { reject(Reject::WrongState); continue; }
      homed_ = false;
      warnings_ = 0;
      for (int i = 0; i < kN; ++i) {
        home_[i] = {};
        if (gen_ != Gen::Jog) jog_v_[i] = 0;  // 剛按過停止、還在減速時，從目前速度接續
        jog_goal_[i] = 0;
      }
      gen_ = Gen::Jog;
      setState(State::Homing);
    } else if (!std::strcmp(verb, "move")) {
      if (std::sscanf(c.s, "%*s %lf %lf %lf", &a, &b, &d) != 3) { reject(Reject::Syntax); continue; }
      if (state_ != State::Ready) { reject(homed_ ? Reject::WrongState : Reject::NotHomed); continue; }
      if (planMove({a, b * kDeg, d * kDeg})) setState(State::Moving);
    } else if (!std::strcmp(verb, "wave")) {
      int cycles = 0;
      if (std::sscanf(c.s, "%*s %7s %lf %lf %d", dof, &a, &b, &cycles) != 4 || b <= 0 || cycles < 2) {
        reject(Reject::Syntax); continue;
      }
      const int k = !std::strcmp(dof, "z") ? 0 : !std::strcmp(dof, "roll") ? 1 : !std::strcmp(dof, "pitch") ? 2 : -1;
      if (k < 0) { reject(Reject::Syntax); continue; }
      if (state_ != State::Ready) { reject(homed_ ? Reject::WrongState : Reject::NotHomed); continue; }
      if (planWave(k, k == 0 ? a : a * kDeg, b, cycles)) setState(State::Moving);
    } else if (!std::strcmp(verb, "stop")) {
      if (state_ == State::Moving) {
        beginStop();
        setState(State::Stopping);
      } else if (state_ == State::Homing) {
        for (double& g : jog_goal_) g = 0;
        setState(State::Idle);
      }
    } else if (!std::strcmp(verb, "speed")) {
      if (std::sscanf(c.s, "%*s %lf", &a) != 1 || a < 1 || a > 100) { reject(Reject::Syntax); continue; }
      speed_ = a / 100;
    } else if (!std::strcmp(verb, "reset")) {
      if (state_ != State::Fault || !servo_dropped_ || reset_ticks_ != 0) { reject(Reject::WrongState); continue; }
      const uint32_t need = regs::kDiEstopOk | regs::kDiSafetyOk;
      if ((di_ & need) != need) { reject(Reject::InputsNotReady); continue; }
      warnings_ = 0;
      reset_ticks_ = 1;
    } else {
      reject(Reject::Syntax);
    }
  }
}

// ---------------------------------------------------------------- 命令產生器

bool Controller::planMove(const Pose& to) {
  const Pose from = kin_.forward(axis_mm_);
  double prev[kN], q[kN], start[kN], per_s = 0;
  kin_.inverse(from, prev);
  std::copy(prev, prev + kN, start);
  constexpr int kSteps = 40;  // 沿路徑取樣：檢查範圍，順便找出每單位 s 最多走幾 mm
  for (int k = 1; k <= kSteps; ++k) {
    const Pose p = lerp(from, to, static_cast<double>(k) / kSteps);
    if (Kinematics::tilt(p) > p_.tilt_max_deg * kDeg) { reject(Reject::OutOfRange); return false; }
    kin_.inverse(p, q);
    for (int i = 0; i < kN; ++i) {
      // 已經在範圍外時，允許往回走
      if (q[i] < std::min(p_.soft_min_mm, start[i]) - 1e-6 ||
          q[i] > std::max(p_.soft_max_mm, start[i]) + 1e-6) { reject(Reject::OutOfRange); return false; }
      per_s = std::max(per_s, std::fabs(q[i] - prev[i]) * kSteps);
      prev[i] = q[i];
    }
  }
  per_s = std::max(per_s, 1e-3);
  curve_.plan(p_.v_max * speed_ / per_s, p_.a_max / per_s, p_.j_max / per_s);
  from_ = from;
  to_ = to;
  gen_ = Gen::Path;
  gen_t_ = stop_len_ = 0;
  settle_ = p_.fifo_target + 2;
  return true;
}

Pose Controller::waveAt(double t) const {
  // 頭尾各用一個週期淡入淡出，避免一開始就要全速
  const double ramp = 1 / wave_hz_, edge = std::min({t, wave_len_ - t, ramp}) / ramp;
  const double env = 0.5 * (1 - std::cos(kPi * std::clamp(edge, 0.0, 1.0)));
  const double w = wave_amp_ * env * std::sin(2 * kPi * wave_hz_ * t);
  Pose p = from_;
  (wave_dof_ == 0 ? p.z : wave_dof_ == 1 ? p.roll : p.pitch) += w;
  return p;
}

bool Controller::planWave(int dof, double amp, double hz, int cycles) {
  from_ = kin_.forward(axis_mm_);
  wave_dof_ = dof;
  wave_amp_ = amp;
  wave_hz_ = hz;
  wave_len_ = cycles / hz;
  // 前兩個週期就涵蓋了淡入和全振幅，用數值差分檢查速度與加速度
  constexpr int kSamples = 128;
  const double h = 2 / hz / kSamples;
  double q[3][kN];
  kin_.inverse(waveAt(0), q[0]);
  kin_.inverse(waveAt(h), q[1]);
  for (int k = 2; k <= kSamples; ++k) {
    const Pose p = waveAt(k * h);
    kin_.inverse(p, q[2]);
    if (Kinematics::tilt(p) > p_.tilt_max_deg * kDeg) { reject(Reject::OutOfRange); return false; }
    for (int i = 0; i < kN; ++i) {
      if (q[2][i] < p_.soft_min_mm || q[2][i] > p_.soft_max_mm) { reject(Reject::OutOfRange); return false; }
      if (std::fabs(q[2][i] - q[1][i]) / h > p_.v_max ||
          std::fabs(q[2][i] - 2 * q[1][i] + q[0][i]) / (h * h) > p_.a_max) { reject(Reject::TooFast); return false; }
      q[0][i] = q[1][i];
      q[1][i] = q[2][i];
    }
  }
  gen_ = Gen::Wave;
  gen_t_ = stop_len_ = 0;
  settle_ = p_.fifo_target + 2;
  return true;
}

void Controller::beginStop() {
  double v = 0;
  for (double c : vel_cmd_) v = std::max(v, std::fabs(c));
  stop_t_ = 0;
  stop_len_ = std::max(0.1, kPi / 2 * v / p_.a_max);
}

void Controller::advance() {
  if (gen_ == Gen::Hold) return;
  if (gen_ == Gen::Jog) {
    const double dv = p_.home_acc * kDt;
    for (int i = 0; i < kN; ++i) {
      jog_v_[i] += std::clamp(jog_goal_[i] - jog_v_[i], -dv, dv);
      axis_mm_[i] += jog_v_[i] * kDt;
    }
    return;
  }
  double rate = 1;
  if (stop_len_ > 0) {
    stop_t_ = std::min(stop_t_ + kDt, stop_len_);
    rate = 0.5 * (1 + std::cos(kPi * stop_t_ / stop_len_));
  }
  gen_t_ += kDt * rate;
  const double len = gen_ == Gen::Path ? curve_.duration() : wave_len_;
  const Pose p = gen_ == Gen::Path ? lerp(from_, to_, curve_.at(gen_t_)) : waveAt(std::min(gen_t_, len));
  kin_.inverse(p, axis_mm_);
  if (gen_t_ >= len || (stop_len_ > 0 && stop_t_ >= stop_len_)) gen_ = Gen::Hold;
}

// ---------------------------------------------------------------- 雜項

bool Controller::allDi(uint32_t bit) const {
  for (int i = 0; i < kN; ++i) if (!di(i, bit)) return false;
  return true;
}

void Controller::setServo(bool on, int except) {
  uint32_t bits = 0;
  for (int i = 0; i < kN; ++i) if (on && i != except) bits |= regs::doServoOn(i);
  bus_.wr(regs::DO, bits);
  servo_on_ = on;
}

void Controller::setState(State s) {
  state_ = s;
  state_tick_ = tick_;
  emit(Event::StateChanged, static_cast<int>(s), -1, 0);
}

void Controller::emit(Event::Kind k, int code, int axis, double value) {
  Event e;
  e.tick = tick_;
  e.kind = k;
  e.code = static_cast<uint8_t>(code);
  e.axis = static_cast<int8_t>(axis);
  e.value = value;
  events_.push(e);
}

void Controller::warn(Event::Kind k, int axis, double value) {
  warnings_ |= 1u << k;
  uint32_t& last = warn_tick_[k][axis];  // 同一種警告每軸每秒最多一次
  if (last && tick_ - last < 1000) return;
  last = tick_;
  emit(k, 0, axis, value);
}

void Controller::publish() {
  Telemetry t;
  t.state = state_;
  t.fault = fault_;
  t.fault_axis = fault_axis_;
  t.homed = homed_;
  for (int i = 0; i < kN; ++i) {
    t.cmd_mm[i] = toMm(i, in_[i].cmd);
    t.enc_mm[i] = toMm(i, in_[i].enc);
    t.enc_vel[i] = vel_enc_[i];
    t.enc_err[i] = in_[i].enc_err;
    t.enc_rej[i] = in_[i].enc_rej;
    t.enc_rev[i] = in_[i].enc_rev;
  }
  t.pose = kin_.forward(t.enc_mm);
  t.di = di_;
  t.di_rej = di_rej_;
  t.fifo = fifo_;
  t.warnings = warnings_;
  tel_seq_.fetch_add(1, std::memory_order_acq_rel);
  tel_ = t;
  tel_seq_.fetch_add(1, std::memory_order_release);
}

Telemetry Controller::telemetry() const {
  Telemetry t;
  uint32_t a, b;
  do {
    a = tel_seq_.load(std::memory_order_acquire);
    t = tel_;
    std::atomic_thread_fence(std::memory_order_acquire);
    b = tel_seq_.load(std::memory_order_relaxed);
  } while (a != b || (a & 1));
  return t;
}

const char* name(State s) {
  static const char* const n[] = {"BOOT", "DISABLED", "ENABLING", "IDLE", "HOMING",
                                  "READY", "MOVING", "STOPPING", "DISABLING", "FAULT"};
  return n[static_cast<int>(s)];
}

const char* name(Fault f) {
  static const char* const n[] = {"NONE", "ESTOP", "SAFETY_CHAIN", "DRIVE_ALARM", "FOLLOW_ERROR",
                                  "LIMIT_SWITCH", "UNDERRUN", "WATCHDOG", "STALL", "TILT",
                                  "ENCODER_NOISE", "ENCODER_DRIFT", "PULSE_DRIFT", "HOME_FAIL",
                                  "ENABLE_TIMEOUT", "FPGA_LOST"};
  return n[static_cast<int>(f)];
}

const char* text(Fault f) {
  static const char* const n[] = {
      "無", "急停", "安全繼電器沒閉合", "驅動器警報", "跟隨誤差過大", "碰到極限開關",
      "FIFO 空了，ARM 來不及餵資料", "ARM 心跳中斷", "有命令卻沒動，可能撞到端點、卡住或編碼器斷線",
      "平台傾角過大", "編碼器線受干擾", "編碼器計數和 Z 相對不上", "脈波線多了或少了脈波",
      "原點復歸失敗", "伺服啟動逾時", "FPGA 沒載入或設定遺失"};
  return n[static_cast<int>(f)];
}

void describe(const Event& e, char* out, size_t n) {
  static const char* const why[] = {"格式不對", "目前狀態不接受這個命令", "還沒歸零",
                                    "超出軟體極限或傾角上限", "超過速度或加速度上限",
                                    "急停、安全繼電器或驅動器警報還沒解除"};
  const int ax = e.axis + 1;
  switch (e.kind) {
    case Event::StateChanged:
      std::snprintf(out, n, "狀態 → %s", name(static_cast<State>(e.code))); break;
    case Event::FaultRaised: {
      const Fault f = static_cast<Fault>(e.code);
      char detail[48] = "";
      switch (f) {
        case Fault::Stall: case Fault::LimitSwitch: case Fault::HomeFail:
          if (e.axis >= 0) std::snprintf(detail, sizeof detail, "（位置 %.2f mm）", e.value);
          break;
        case Fault::FollowError: case Fault::EncoderDrift: case Fault::PulseDrift:
          std::snprintf(detail, sizeof detail, "（差 %.3f mm）", e.value); break;
        case Fault::EncoderNoise:
          std::snprintf(detail, sizeof detail, "（20 ms 內反轉 %.0f 次）", e.value); break;
        case Fault::Tilt:
          std::snprintf(detail, sizeof detail, "（%.1f 度）", e.value); break;
        default: break;
      }
      if (e.axis >= 0) std::snprintf(out, n, "故障 %s：第 %d 軸%s%s", name(f), ax, text(f), detail);
      else             std::snprintf(out, n, "故障 %s：%s%s", name(f), text(f), detail);
      break;
    }
    case Event::AxisHomed:
      std::snprintf(out, n, "第 %d 軸找到原點，感測器邊緣到 Z 相 %.2f mm", ax, e.value); break;
    case Event::ResetBlocked:
      std::snprintf(out, n, "第 %d 軸驅動器警報清不掉，故障維持", ax); break;
    case Event::Rejected:
      std::snprintf(out, n, "命令被拒絕：%s", why[e.code]); break;
    case Event::WarnEncoderNoise:
      std::snprintf(out, n, "警告：第 %d 軸編碼器線有雜訊，20 ms 內反轉 %.0f 次", ax, e.value); break;
    case Event::WarnEncoderDrift:
      std::snprintf(out, n, "警告：第 %d 軸編碼器計數偏了 %.3f mm（和 Z 相核對）", ax, e.value); break;
    case Event::WarnPulseDrift:
      std::snprintf(out, n, "警告：第 %d 軸靜止時位置和命令差 %.3f mm，脈波線可能受干擾", ax, e.value); break;
    case Event::WarnBrakeSlip:
      std::snprintf(out, n, "警告：伺服已關閉，第 %d 軸仍以 %.1f mm/s 移動，煞車沒夾住", ax, e.value); break;
    case Event::WarnHomeNearZ:
      std::snprintf(out, n, "警告：第 %d 軸原點感測器離 Z 相只有 %.2f mm，可能跳一圈", ax, e.value); break;
  }
}
