#pragma once
// FPGA 的行為模型。暫存器語意完全照 common/fpga_regs.h。

#include "../common/fpga_regs.h"
#include "../control/fpga_bus.h"
#include "signals.h"

class FpgaModel : public FpgaBus {
 public:
  static constexpr int kN = regs::kAxes;
  static constexpr int kStepsPerMs = 20;                                        // 一步 50 µs
  static constexpr int kClocksPerStep = regs::kClockHz / 1000 / kStepsPerMs;    // 5000

  // ---- ARM 端 ----
  uint32_t rd(uint32_t off) override;
  void     wr(uint32_t off, uint32_t v) override;

  // ---- 硬體端：每 50 µs 先 begin() 再 end() ----
  struct Motion { int64_t from[kN], to[kN]; };  // 這一步要送出的脈波位置，Q32.32
  Motion begin();
  void   end(const double enc0[kN], const double enc1[kN], const bool enc_ok[kN],
             const GlitchList enc_glitch[kN], uint32_t di_raw, int cpr);

  void     setConfigured(bool on);                // false：沒載入，或執行中掉設定
  bool     configured() const { return configured_; }
  bool     squareWave() const { return wave_on_; }  // 給 I/O 子板的致能方波
  uint32_t doPins() const { return configured_ ? do_ : 0xFFFFFFFF; }  // 沒載入時弱上拉成高電位
  int      stepHighCk() const { return step_high_ck_; }

 private:
  void tick();  // 1 kHz
  void startStopping(uint32_t why);
  void debounce(uint32_t raw);

  bool     configured_ = false, wave_on_ = false;
  uint32_t ctrl_ = 0, fault_ = 0, fault_first_ = 0, tick_ = 0, do_ = 0;
  uint32_t state_ = regs::kIdle;
  uint32_t heartbeat_ = 0;
  int      wdt_ms_ = 20, wdt_left_ = 20, stop_ms_ = 60, stop_n_ = 0, parked_ms_ = 0;
  int      di_filt_us_ = 1000, enc_filt_ck_ = 20, z_filt_ck_ = 100, step_high_ck_ = 80, dir_setup_ck_ = 100;
  bool     wdt_dead_ = false;

  struct Entry { int64_t t[kN]; };
  Entry    staged_ = {}, fifo_[regs::kFifoDepth] = {};
  uint32_t fifo_rd_ = 0, fifo_n_ = 0;
  int64_t pos_[kN] = {}, delta_[kN] = {}, v0_[kN] = {};
  int     sub_ = 0;
  int32_t fe_limit_[kN] = {};

  QuadInput enc_[kN];
  uint32_t  di_ = 0, di_raw_ = 0, di_rej_ = 0;
  int       di_cnt_[32] = {};
  int32_t   home_cand_[kN] = {}, home_latch_[kN] = {};
  uint32_t  home_count_[kN] = {};

  struct Shadow { int32_t cmd, enc, z_latch, home_latch; uint32_t z_count, home_count, err, rej, rev; } snap_[kN] = {};
};
