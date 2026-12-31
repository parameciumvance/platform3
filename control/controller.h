#pragma once
// 三軸平台的控制程式核心。每 1 ms 呼叫一次 tick()。
// 同一份程式碼在 DE10-Nano 上由即時執行緒呼叫，在 PC 上由模擬器呼叫。
//
// tick() 裡不配置記憶體、不做檔案或網路 I/O。
// 命令用 post() 丟進來，事件用 poll() 取走，兩個都可以從別的執行緒呼叫。
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "../common/fpga_regs.h"
#include "fpga_bus.h"
#include "kinematics.h"
#include "params.h"
#include "scurve.h"

enum class State : uint8_t {
  Boot,       // 等 FPGA 載入
  Disabled,   // 伺服關閉、煞車夾住
  Enabling,
  Idle,       // 已激磁，還沒歸零
  Homing,
  Ready,      // 已歸零，可以下移動命令
  Moving,
  Stopping,   // 使用者要求停止，沿原路徑減速
  Disabling,
  Fault,
};

enum class Fault : uint8_t {
  None,
  EStop,          // 急停
  SafetyChain,    // 安全繼電器沒閉合
  DriveAlarm,     // 驅動器警報
  FollowError,    // 跟隨誤差過大
  LimitSwitch,    // 碰到極限開關
  Underrun,       // FIFO 空了：ARM 來不及餵
  Watchdog,       // ARM 心跳中斷
  Stall,          // 有命令卻沒動：撞到端點或卡住
  Tilt,           // 平台傾角過大
  EncoderNoise,   // 編碼器線受干擾
  EncoderDrift,   // 編碼器計數和 Z 相對不起來
  PulseDrift,     // 脈波多了或少了
  HomeFail,
  EnableTimeout,
  FpgaLost,       // FPGA 沒載入或掉設定
};

const char* name(State s);
const char* name(Fault f);   // 英文代號，給腳本比對
const char* text(Fault f);   // 中文說明

struct Event {
  enum Kind : uint8_t {
    StateChanged, FaultRaised, AxisHomed, ResetBlocked, Rejected,
    WarnEncoderNoise, WarnEncoderDrift, WarnPulseDrift, WarnBrakeSlip, WarnHomeNearZ,
  };
  uint32_t tick = 0;
  Kind     kind = StateChanged;
  uint8_t  code = 0;    // State、Fault 或 Reject
  int8_t   axis = -1;
  double   value = 0;
};
enum class Reject : uint8_t { Syntax, WrongState, NotHomed, OutOfRange, TooFast, InputsNotReady };
void describe(const Event& e, char* out, size_t n);

struct Telemetry {
  State    state = State::Boot;
  Fault    fault = Fault::None;
  int      fault_axis = -1;
  bool     homed = false;
  double   cmd_mm[3] = {};   // FPGA 已送出的命令位置
  double   enc_mm[3] = {};   // 編碼器位置
  double   enc_vel[3] = {};  // mm/s
  Pose     pose;             // 由編碼器位置換算
  uint32_t enc_err[3] = {}, enc_rej[3] = {}, enc_rev[3] = {}, di_rej = 0;
  uint32_t di = 0, fifo = 0, warnings = 0;  // warnings：第 n bit = Event::Kind n
};

// 單一生產者、單一消費者的環形佇列，不用鎖
template <class T, unsigned N>
class Ring {
  static_assert((N & (N - 1)) == 0, "N 要是 2 的次方");
 public:
  bool push(const T& v) {
    const unsigned h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) == N) return false;
    buf_[h % N] = v;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool pop(T& v) {
    const unsigned t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return false;
    v = buf_[t % N];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
 private:
  T buf_[N];
  std::atomic<unsigned> head_{0}, tail_{0};
};

class Controller {
 public:
  Controller(FpgaBus& bus, const ControlParams& params);

  void tick();                      // 即時執行緒，每 1 ms 一次
  bool post(const char* command);   // 太長或佇列滿了回傳 false
  bool poll(Event& e) { return events_.pop(e); }
  Telemetry telemetry() const;      // 任何執行緒都能讀

  static const char* help();

 private:
  static constexpr int kN = regs::kAxes;
  static constexpr int kVelWindow = 20;  // 用 20 ms 的差分算速度

  struct AxisIn {
    int32_t  cmd, enc, z_latch, home_latch;
    uint32_t z_count, home_count, enc_err, enc_rej, enc_rev;
  };
  struct Command { char s[80]; };

  // 每個週期的步驟
  bool boot();
  void readInputs();
  void handleCommands();
  void monitor();
  void runState();
  void feed();
  void publish();

  // 狀態與故障
  void setState(State s);
  void raise(Fault f, int axis, double value);
  void raiseFromFpga();
  void emit(Event::Kind k, int code, int axis, double value);
  void warn(Event::Kind k, int axis, double value);
  void reject(Reject r) { emit(Event::Rejected, static_cast<int>(r), -1, 0); }
  void enablingStep();
  void homingStep();
  void faultStep();

  // 命令產生器：呼叫一次往前 1 ms
  void advance();
  bool planMove(const Pose& to);
  bool planWave(int dof, double amp, double hz, int cycles);
  Pose waveAt(double t) const;
  void beginStop();

  // 換算
  double toMm(int axis, double counts) const { return (counts - ref_[axis]) / cpm_; }
  double toCounts(int axis, double mm) const { return ref_[axis] + mm * cpm_; }
  bool   di(int axis, uint32_t bit) const { return (di_ & regs::di(axis, bit)) != 0; }
  bool   allDi(uint32_t bit) const;
  void   setCtrl(uint32_t v) { ctrl_ = v; bus_.wr(regs::CTRL, v); }
  void   setServo(bool on, int except = -1);

  FpgaBus&      bus_;
  ControlParams p_;
  Kinematics    kin_;
  double        cpm_;

  State    state_ = State::Boot;
  Fault    fault_ = Fault::None;
  int      fault_axis_ = -1;
  bool     homed_ = false;
  bool     feeding_ = false;     // RUN 中，必須持續餵 FIFO
  bool     servo_on_ = false;
  uint32_t tick_ = 0, state_tick_ = 0, ctrl_ = 0, warnings_ = 0;

  // 本週期讀到的輸入
  AxisIn   in_[kN] = {};
  uint32_t status_ = 0, fpga_fault_ = 0, fifo_ = 0, di_ = 0, di_rej_ = 0;
  int32_t  hist_cmd_[kVelWindow][kN] = {}, hist_enc_[kVelWindow][kN] = {};
  double   vel_cmd_[kN] = {}, vel_enc_[kN] = {};
  uint32_t hist_valid_ = 0;

  // 座標：counts = ref + mm * counts_per_mm
  double   ref_[kN] = {};

  // 命令產生器
  enum class Gen : uint8_t { Hold, Path, Wave, Jog };
  Gen      gen_ = Gen::Hold;
  double   axis_mm_[kN] = {};
  double   gen_t_ = 0, speed_ = 1;
  Pose     from_, to_;
  SCurve   curve_;
  int      wave_dof_ = 0;
  double   wave_amp_ = 0, wave_hz_ = 1, wave_len_ = 0;
  double   stop_t_ = 0, stop_len_ = 0;   // 停止時把軌跡時間放慢到 0，路徑不變
  double   jog_v_[kN] = {}, jog_goal_[kN] = {};
  int      settle_ = 0;

  struct HomeAxis { int phase, wait; uint32_t z_count; int32_t edge, z; } home_[kN] = {};

  // 監控用的累計
  int      stall_ms_[kN] = {}, slip_ms_[kN] = {};
  uint32_t noise_mark_[kN] = {}, warn_tick_[16][kN] = {};
  struct ZCheck {
    int32_t  ref = 0, r = 0, at = 0;    // 原點那個 Z 相的計數；待確認的偏差與位置
    uint32_t seen = 0;
    bool     pending = false, left = false;
    double   warned = 0;
  } z_[kN];
  double   warned_pulse_[kN] = {};
  bool     servo_dropped_ = false;
  int      reset_ticks_ = 0;

  Ring<Command, 16> commands_;
  Ring<Event, 256>  events_;

  // telemetry 用 seqlock 發布，讀的人不會卡住即時執行緒
  mutable std::atomic<uint32_t> tel_seq_{0};
  Telemetry tel_;
};
