#include "fpga_model.h"

#include <algorithm>
#include <cstdlib>

using namespace regs;

uint32_t FpgaModel::rd(uint32_t off) {
  if (!configured_) return 0;  // 真的硬體在這時存取 bridge 會卡住，見 target_de10/main.cpp
  switch (off) {
    case ID:          return kId;
    case VERSION:     return kVersion;
    case CTRL:        return ctrl_;
    case STATUS:      return state_ | (fifo_n_ >= kFifoDepth ? kStatusFifoFull : 0) | (wave_on_ ? kStatusOutOn : 0);
    case FAULT:       return fault_;
    case FAULT_FIRST: return fault_first_;
    case WDT_MS:      return static_cast<uint32_t>(wdt_ms_);
    case TICK:        return tick_;
    case FIFO_LEVEL:  return fifo_n_;
    case STOP_MS:     return static_cast<uint32_t>(stop_ms_);
    case DI:          return di_;
    case DI_RAW:      return di_raw_;
    case DO:          return do_;
    case DI_FILT_US:  return static_cast<uint32_t>(di_filt_us_);
    case ENC_FILT_CK: return static_cast<uint32_t>(enc_filt_ck_);
    case STEP_HIGH_CK: return static_cast<uint32_t>(step_high_ck_);
    case DIR_SETUP_CK: return static_cast<uint32_t>(dir_setup_ck_);
    case DI_REJ:      return di_rej_;
    case Z_FILT_CK:   return static_cast<uint32_t>(z_filt_ck_);
    default: break;
  }
  if (off >= kAxisBase && off < kAxisBase + kN * kAxisStride) {
    const int n = static_cast<int>((off - kAxisBase) / kAxisStride);
    const Shadow& s = snap_[n];
    switch ((off - kAxisBase) % kAxisStride) {
      case CMD:        return static_cast<uint32_t>(s.cmd);
      case ENC:        return static_cast<uint32_t>(s.enc);
      case Z_LATCH:    return static_cast<uint32_t>(s.z_latch);
      case Z_COUNT:    return s.z_count;
      case HOME_LATCH: return static_cast<uint32_t>(s.home_latch);
      case HOME_COUNT: return s.home_count;
      case ENC_ERR:    return s.err;
      case ENC_REJ:    return s.rej;
      case ENC_REV:    return s.rev;
      case FE_LIMIT:   return static_cast<uint32_t>(fe_limit_[n]);
      default: break;
    }
  }
  return 0;
}

void FpgaModel::wr(uint32_t off, uint32_t v) {
  if (!configured_) return;
  switch (off) {
    case CTRL:
      ctrl_ = v & (kCtrlOutEn | kCtrlRun);
      if ((v & kCtrlStop) && state_ == kRun) startStopping(kFaultArmStop);
      return;
    case FAULT:
      fault_ &= ~v;
      if (fault_ == 0) fault_first_ = 0;
      return;
    case HEARTBEAT:
      if (v != heartbeat_) { wdt_left_ = wdt_ms_; wdt_dead_ = false; }
      heartbeat_ = v;
      return;
    case WDT_MS:       wdt_ms_ = wdt_left_ = static_cast<int>(v); return;
    case FIFO_PUSH:
      if ((state_ == kIdle || state_ == kRun) && fifo_n_ < kFifoDepth) fifo_[(fifo_rd_ + fifo_n_++) % kFifoDepth] = staged_;
      return;
    case STOP_MS:      stop_ms_ = std::max(1, static_cast<int>(v)); return;
    case DO:           do_ = v; return;
    case DI_FILT_US:   di_filt_us_ = static_cast<int>(v); return;
    case ENC_FILT_CK:  enc_filt_ck_ = static_cast<int>(v); return;
    case Z_FILT_CK:    z_filt_ck_ = static_cast<int>(v); return;
    case STEP_HIGH_CK: step_high_ck_ = static_cast<int>(v); return;
    case DIR_SETUP_CK: dir_setup_ck_ = static_cast<int>(v); return;
    case SNAP:
      for (int i = 0; i < kN; ++i)
        snap_[i] = {static_cast<int32_t>(pos_[i] >> 32), enc_[i].count, enc_[i].z_latch, home_latch_[i],
                    enc_[i].z_count, home_count_[i], enc_[i].illegal, enc_[i].rejected, enc_[i].reversals};
      return;
    default: break;
  }
  if (off >= kAxisBase && off < kAxisBase + kN * kAxisStride) {
    const int n = static_cast<int>((off - kAxisBase) / kAxisStride);
    switch ((off - kAxisBase) % kAxisStride) {
      case TGT_INT:
        staged_.t[n] = static_cast<int64_t>((static_cast<uint64_t>(v) << 32) |
                                            (static_cast<uint64_t>(staged_.t[n]) & 0xFFFFFFFFull));
        return;
      case TGT_FRAC:
        staged_.t[n] = static_cast<int64_t>((static_cast<uint64_t>(staged_.t[n]) & ~0xFFFFFFFFull) | v);
        return;
      case FE_LIMIT: fe_limit_[n] = static_cast<int32_t>(v); return;
      case PRELOAD:
        if (state_ != kIdle) return;
        pos_[n] = static_cast<int64_t>(static_cast<uint64_t>(v) << 32);
        fifo_n_ = 0;
        return;
      default: break;
    }
  }
}

void FpgaModel::startStopping(uint32_t why) {
  fault_ |= why;
  fault_first_ = why;
  fifo_n_ = 0;
  bool moving = false;
  for (int i = 0; i < kN; ++i) {
    v0_[i] = delta_[i];
    moving = moving || delta_[i] != 0;
  }
  stop_n_ = 0;
  state_ = moving ? kStopping : kHalted;
  if (!moving) for (auto& d : delta_) d = 0;
}

void FpgaModel::tick() {
  ++tick_;
  const bool out_en = ctrl_ & kCtrlOutEn;

  if (out_en && wdt_left_ > 0 && --wdt_left_ == 0) wdt_dead_ = true;

  // 故障條件。HALTED 之後不再累加，保留現場
  uint32_t f = 0;
  if (wdt_dead_) f |= kFaultWatchdog;
  if (!(di_ & kDiEstopOk)) f |= kFaultEstop;
  for (int i = 0; i < kN; ++i) {
    if (!(di_ & regs::di(i, kDiAlarmOk))) f |= kFaultAlarm0 << i;
    if (std::abs(static_cast<int32_t>(pos_[i] >> 32) - enc_[i].count) > fe_limit_[i]) f |= kFaultFollow0 << i;
  }

  switch (state_) {
    case kIdle:
      for (auto& d : delta_) d = 0;
      if (ctrl_ & kCtrlRun) state_ = kRun;
      else break;
      [[fallthrough]];
    case kRun: {
      if (!(ctrl_ & kCtrlRun)) {
        for (auto& d : delta_) d = 0;
        fifo_n_ = 0;
        state_ = kIdle;
        break;
      }
      if (f) { startStopping(f); break; }
      if (fifo_n_ == 0) { startStopping(kFaultUnderrun); break; }
      const Entry e = fifo_[fifo_rd_];
      fifo_rd_ = (fifo_rd_ + 1) % kFifoDepth;
      --fifo_n_;
      uint32_t lim = 0;
      for (int i = 0; i < kN; ++i) {
        const int64_t d = e.t[i] - pos_[i];
        // 只擋往極限方向的移動，讓軸還能自己退出來
        if ((d > 0 && !(di_ & regs::di(i, kDiLimPOk))) || (d < 0 && !(di_ & regs::di(i, kDiLimNOk)))) lim |= kFaultLimit0 << i;
      }
      if (lim) { startStopping(lim); break; }
      for (int i = 0; i < kN; ++i) delta_[i] = e.t[i] - pos_[i];
      break;
    }
    case kStopping:
      fault_ |= f;
      break;
    case kHalted:
      if (!(ctrl_ & kCtrlRun) && fault_ == 0) state_ = kIdle;
      break;
    default: break;
  }

  if (state_ == kStopping) {
    // 三軸乘上同一個遞減比例，所以同時停，而且沿著原本的方向停
    if (++stop_n_ > stop_ms_) {
      for (auto& d : delta_) d = 0;
      state_ = kHalted;
    } else {
      for (int i = 0; i < kN; ++i)
        delta_[i] = v0_[i] / (2 * stop_ms_) * (2 * (stop_ms_ - stop_n_) + 1);
    }
  }

  // ARM 掛掉時先停穩，再收掉方波讓 I/O 子板關閉輸出
  parked_ms_ = (state_ == kHalted || state_ == kIdle) ? parked_ms_ + 1 : 0;
  wave_on_ = out_en && !(wdt_dead_ && parked_ms_ > 100);
}

FpgaModel::Motion FpgaModel::begin() {
  Motion m;
  if (!configured_) {
    for (int i = 0; i < kN; ++i) m.from[i] = m.to[i] = 0;
    return m;
  }
  if (sub_ == 0) tick();
  // 1 ms 的位移平均分給 20 步；最後一步補足餘數，不累積誤差
  for (int i = 0; i < kN; ++i) {
    const int64_t part = delta_[i] / kStepsPerMs;
    m.from[i] = pos_[i];
    pos_[i] += (sub_ == kStepsPerMs - 1) ? delta_[i] - part * (kStepsPerMs - 1) : part;
    m.to[i] = pos_[i];
  }
  sub_ = (sub_ + 1) % kStepsPerMs;
  return m;
}

void FpgaModel::end(const double enc0[kN], const double enc1[kN], const bool enc_ok[kN],
                    const GlitchList enc_glitch[kN], uint32_t di_raw, int cpr) {
  if (!configured_) return;
  for (int i = 0; i < kN; ++i)
    if (enc_ok[i]) enc_[i].step(enc0[i], enc1[i], kClocksPerStep, enc_glitch[i], enc_filt_ck_, z_filt_ck_, cpr);
  debounce(di_raw);
}

void FpgaModel::debounce(uint32_t raw) {
  constexpr int kStepUs = 1000 / kStepsPerMs;
  di_raw_ = raw;
  for (int b = 0; b < 32; ++b) {
    const uint32_t m = 1u << b;
    const int ax = b / 8;
    const bool is_home = ax < kN && (b % 8) == 2;
    if (!((raw ^ di_) & m)) {
      if (di_cnt_[b] > 0) ++di_rej_;
      di_cnt_[b] = 0;
      continue;
    }
    if (di_cnt_[b] == 0 && is_home) home_cand_[ax] = enc_[ax].count;  // 位置取變化的起點，不受濾波延遲影響
    di_cnt_[b] += kStepUs;
    if (di_cnt_[b] >= di_filt_us_) {
      di_ ^= m;
      di_cnt_[b] = 0;
      if (is_home) { home_latch_[ax] = home_cand_[ax]; ++home_count_[ax]; }
    }
  }
}

void FpgaModel::setConfigured(bool on) {
  if (on == configured_) return;
  *this = FpgaModel();  // 載入或掉設定，暫存器都回到初值
  configured_ = on;
}
