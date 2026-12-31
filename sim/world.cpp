#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <sstream>

#define D(name) {#name, &p.name, nullptr}
#define I(name) {#name, nullptr, &p.name}
std::vector<ParamRef> bindParams(SimParams& p) {
  return {D(stroke_mm), D(lead_mm), D(limit_n_mm), D(limit_p_mm), D(home_sensor_mm),
          D(start1_mm), D(start2_mm), D(start3_mm), D(coulomb_n), D(viscous),
          D(stop_stiffness), D(stop_damping), D(brake_n), D(brake_close_ms), D(brake_open_ms),
          D(rotor_kgcm2), D(mass_kg), D(ixx), D(iyy), D(cg_x_mm), D(cg_y_mm),
          D(x1_mm), D(y1_mm), D(x2_mm), D(y2_mm), D(x3_mm), D(y3_mm),
          D(rated_nm), D(peak_nm), D(kpp), D(vel_bw_hz), D(feedforward), D(cmd_filter_ms),
          D(torque_lag_ms), D(dev_alarm_mm), D(overload_s), D(pulse_filter_ns), D(dynamic_brake),
          I(counts_per_rev), D(sensor_bounce_ms), D(relay_brake_ms), D(relay_sto_ms),
          I(charge_pump), D(fpga_boot_ms), D(arm_ppm), I(seed)};
}
#undef D
#undef I

World::World(const SimParams& p) : p_(p), rng_(static_cast<uint64_t>(p.seed)), boot_at_(p.fpga_boot_ms * 1e-3) {
  plant_.configure(p);
  for (int i = 0; i < kN; ++i) {
    drive_[i].configure(p, plant_.axisMass(i));
    sw_[i][0].on = positionMm(i) >= p.limit_p_mm;
    sw_[i][1].on = positionMm(i) <= p.limit_n_mm;
    sw_[i][2].on = positionMm(i) <= p.home_sensor_mm;
  }
}

void World::step() {
  const double t = time();

  if (!fpga_.configured() && !f_.fpga_off && t >= boot_at_) fpga_.setConfigured(true);
  if (t >= next_arm_) {
    if (arm_tick_ && !f_.arm_dead && t >= arm_stall_until_) arm_tick_();
    next_arm_ += 1e-3 * (1 + p_.arm_ppm * 1e-6);
  }

  const FpgaModel::Motion mo = fpga_.begin();

  // I/O 子板：收得到方波才打開輸出，方波停 5 ms 就關
  if (fpga_.configured() && fpga_.squareWave()) wave_seen_ = t;
  out_on_ = !f_.power24_off && (!p_.charge_pump || (wave_seen_ >= 0 && t - wave_seen_ < 5e-3));
  const uint32_t pins = out_on_ ? fpga_.doPins() : 0;

  GlitchList gp[kN], ge[kN];
  addGlitches(gp, ge);
  safety();

  double force[kN], hold[kN], c0[kN], c1[kN];
  bool enc_ok[kN];
  const double counts_per_m = p_.counts_per_rev / (p_.lead_mm * 1e-3);
  for (int i = 0; i < kN; ++i) {
    ServoDrive::In in;
    in.pulses = out_on_ ? pulse_in_[i].step(mo.from[i], mo.to[i], FpgaModel::kClocksPerStep, fpga_.stepHighCk(),
                                            gp[i], static_cast<int>(p_.pulse_filter_ns / 10))
                        : 0;
    in.servo_on = pins & regs::doServoOn(i);
    in.alarm_reset = pins & regs::doAlarmReset(i);
    in.sto_ok = sto_ok_ && !f_.power24_off;
    in.q = plant_.q[i];
    in.v = plant_.v[i];
    drive_[i].step(kStep, in);
    force[i] = drive_[i].force();

    // 煞車斷電夾住；夾緊與放開都有機械延遲
    const bool want_closed = !(drive_[i].brakeRelease() && brake_supply_ && !f_.power24_off);
    if (want_closed == brake_closed_[i]) brake_t_[i] = 0;
    else if ((brake_t_[i] += kStep) >= (want_closed ? p_.brake_close_ms : p_.brake_open_ms) * 1e-3) {
      brake_closed_[i] = want_closed;
      brake_t_[i] = 0;
    }
    hold[i] = p_.coulomb_n + f_.jam[i] + (brake_closed_[i] ? p_.brake_n * f_.brake_ratio[i] : 0);
    c0[i] = plant_.q[i] * counts_per_m;
    enc_ok[i] = !f_.enc_cut[i];
  }
  plant_.step(kStep, force, hold);
  for (int i = 0; i < kN; ++i) c1[i] = plant_.q[i] * counts_per_m;

  fpga_.end(c0, c1, enc_ok, ge, sensors(), p_.counts_per_rev);
  ++steps_;
}

void World::addGlitches(GlitchList pulse[kN], GlitchList enc[kN]) {
  const double t = time();
  constexpr int ck = FpgaModel::kClocksPerStep;
  for (const Emi& e : emi_) {
    if (t > e.until) continue;
    for (int i = 0; i < kN; ++i) {
      if (!(e.axis_mask >> i & 1)) continue;
      auto each = [&](int lines, auto&& put) {
        for (int l = 0; l < lines; ++l)
          for (int k = rng_.poisson(e.rate * kStep); k > 0; --k) {
            // 分兩行取亂數：函式引數的求值順序由編譯器決定，寫在一起的話 PC 和 ARM 會不一樣
            const int start = static_cast<int>(rng_.uniform() * ck);
            const double width = rng_.logUniform(e.w0, e.w1);
            put(static_cast<uint8_t>(l), start, width);
            ++glitches_;
          }
      };
      if (e.lines & kPulse) each(2, [&](uint8_t l, int s, double ns) { pulse[i].add(l, s, static_cast<int>(ns / 10), ck); });
      if (e.lines & kEnc)   each(3, [&](uint8_t l, int s, double ns) { enc[i].add(l, s, static_cast<int>(ns / 10), ck); });
      // 24 V 輸入是每 50 µs 掃描一次，毛刺要蓋到掃描瞬間才看得到
      if (e.lines & kDi)    each(4, [&](uint8_t l, int s, double ns) {
        const double end = t + s * 1e-8 + ns * 1e-9;
        if (end > t + kStep) di_glitch_until_[i][l] = std::max(di_glitch_until_[i][l], end);
      });
    }
  }
  emi_.erase(std::remove_if(emi_.begin(), emi_.end(), [t](const Emi& e) { return t > e.until; }), emi_.end());
  for (int i = 0; i < kN; ++i) { pulse[i].sort(); enc[i].sort(); }
}

void World::safety() {
  // 延時型安全繼電器：先夾煞車，再切扭矩，不管 FPGA 或 ARM 有沒有反應
  if (f_.estop) {
    estop_t_ += kStep;
    if (estop_t_ > p_.relay_brake_ms * 1e-3) brake_supply_ = false;
    if (estop_t_ > p_.relay_sto_ms * 1e-3) sto_ok_ = false;
  } else {
    estop_t_ = 0;
    brake_supply_ = sto_ok_ = true;
  }
}

uint32_t World::sensors() {
  if (f_.power24_off) return 0;  // 24 V 沒了，全部讀成斷線
  const double t = time();
  uint32_t di = 0;
  for (int i = 0; i < kN; ++i) {
    const double x = positionMm(i), h = 0.1;  // 開關的遲滯
    const double at[3] = {p_.limit_p_mm, p_.limit_n_mm, homeSensorMm(i)};
    bool level[3];
    for (int k = 0; k < 3; ++k) {
      Switch& s = sw_[i][k];
      const bool now = k == 0 ? x >= at[0] - (s.on ? h : -h) : x <= at[k] + (s.on ? h : -h);
      if (now != s.on) { s.on = now; s.bounce_until = t + p_.sensor_bounce_ms * 1e-3 * rng_.uniform(0.5, 1); }
      level[k] = (t < s.bounce_until && rng_.uniform() < 0.4) ? !s.on : s.on;  // 接點彈跳
    }
    bool bit[4] = {!level[0], !level[1], level[2], drive_[i].alarm() == DriveAlarm::None && sto_ok_};
    for (int k = 0; k < 2; ++k) {
      if (f_.limit_stuck[i][k]) bit[k] = true;   // 接點黏住，永遠回報「沒碰到」
      if (f_.limit_cut[i][k]) bit[k] = false;    // 斷線，常閉接點讀成觸發
    }
    if (f_.home_dead[i]) bit[2] = false;
    for (int k = 0; k < 4; ++k)
      if (t < di_glitch_until_[i][k]) bit[k] = !bit[k];
    if (bit[0]) di |= regs::di(i, regs::kDiLimPOk);
    if (bit[1]) di |= regs::di(i, regs::kDiLimNOk);
    if (bit[2]) di |= regs::di(i, regs::kDiHome);
    if (bit[3]) di |= regs::di(i, regs::kDiAlarmOk);
    if (drive_[i].ready()) di |= regs::di(i, regs::kDiReady);
  }
  if (!f_.estop) di |= regs::kDiEstopOk;
  if (sto_ok_) di |= regs::kDiSafetyOk;
  return di;
}

// ---------------------------------------------------------------- 故障注入

const char* World::help() {
  return
      "emi axis=<1-3|all> lines=<pulse,enc,di> rate=<每條線每秒幾次> width=<ns>-<ns> dur=<秒>\n"
      "limit_stuck axis= side=<p|n> on=<0|1>   極限開關黏住，不會觸發\n"
      "limit_cut axis= side=<p|n> on=<0|1>     極限開關斷線\n"
      "home_shift axis= mm=                    原點感測器被撞歪\n"
      "home_dead axis= on=<0|1>                原點感測器壞掉\n"
      "enc_cut axis= on=<0|1>                  編碼器線斷掉\n"
      "jam axis= n=                            機構卡住（額外摩擦力，N）\n"
      "payload kg= x= y=                       加負載，位置 mm\n"
      "brake axis= ratio=<0-1>                 煞車夾持力剩幾成\n"
      "alarm axis=                             驅動器過電流跳機\n"
      "estop on=<0|1>                          按下 / 復歸急停\n"
      "power24 on=<0|1>                        24 V 斷電\n"
      "arm_stall ms=                           控制程式卡住一段時間\n"
      "arm_kill on=<0|1>                       控制程式當掉 / 恢復\n"
      "fpga on=<0|1>                           FPGA 掉設定 / 重新載入\n"
      "clear                                   解除所有注入的故障";
}

bool World::inject(const std::string& cmd, std::string& err) {
  static const std::map<std::string, std::string> allowed = {
      {"emi", " axis lines rate width dur "}, {"limit_stuck", " axis side on "}, {"limit_cut", " axis side on "},
      {"home_shift", " axis mm "}, {"home_dead", " axis on "}, {"enc_cut", " axis on "}, {"jam", " axis n "},
      {"payload", " kg x y "}, {"brake", " axis ratio "}, {"alarm", " axis "}, {"estop", " on "},
      {"power24", " on "}, {"arm_stall", " ms "}, {"arm_kill", " on "}, {"fpga", " on "}, {"clear", ""}};
  std::istringstream in(cmd);
  std::string verb, tok;
  in >> verb;
  const auto rule = allowed.find(verb);
  if (rule == allowed.end()) { err = "不認得的故障：" + verb; return false; }

  std::map<std::string, std::string> kv;
  while (in >> tok) {
    const auto eq = tok.find('=');
    if (eq == std::string::npos) { err = "參數要寫成 名稱=值：" + tok; return false; }
    if (rule->second.find(" " + tok.substr(0, eq) + " ") == std::string::npos) {
      err = verb + " 沒有這個參數：" + tok.substr(0, eq);
      return false;
    }
    kv[tok.substr(0, eq)] = tok.substr(eq + 1);
  }
  std::string bad;
  auto num = [&](const char* k, double def) {
    const auto it = kv.find(k);
    if (it == kv.end()) return def;
    char* end = nullptr;
    const double v = std::strtod(it->second.c_str(), &end);
    if (end == it->second.c_str() || *end) bad = k;
    return v;
  };
  int mask = 7;
  if (kv.count("axis") && kv["axis"] != "all") {
    const int n = std::atoi(kv["axis"].c_str());
    if (n < 1 || n > kN) { err = "axis 要是 1、2、3 或 all"; return false; }
    mask = 1 << (n - 1);
  }
  if (kv.count("side") && kv["side"] != "p" && kv["side"] != "n") { err = "side 要是 p（伸出端）或 n（縮回端）"; return false; }
  auto each = [&](auto&& fn) { for (int i = 0; i < kN; ++i) if (mask >> i & 1) fn(i); };

  const bool   on = num("on", 1) != 0;
  const int    side = kv.count("side") && kv["side"] == "n" ? 1 : 0;
  const double mm = num("mm", 0), n = num("n", 0), kg = num("kg", 0), x = num("x", 0), y = num("y", 0);
  const double ratio = num("ratio", 1), ms = num("ms", 0), rate = num("rate", 1000), dur = num("dur", 1);
  if (!bad.empty()) { err = "看不懂參數 " + bad; return false; }

  if (verb == "emi") {
    Emi e{mask, 0, rate, 50, 500, time() + dur};
    std::istringstream ls(kv.count("lines") ? kv["lines"] : "pulse,enc,di");
    while (std::getline(ls, tok, ',')) {
      if (tok == "pulse") e.lines |= kPulse;
      else if (tok == "enc") e.lines |= kEnc;
      else if (tok == "di") e.lines |= kDi;
      else { err = "lines 只能是 pulse、enc、di"; return false; }
    }
    if (kv.count("width")) {
      const std::string& w = kv["width"];
      const auto dash = w.find('-');
      e.w0 = std::max(10.0, std::atof(w.c_str()));
      e.w1 = dash == std::string::npos ? e.w0 : std::max(e.w0, std::atof(w.c_str() + dash + 1));
    }
    emi_.push_back(e);
  }
  else if (verb == "limit_stuck") each([&](int i) { f_.limit_stuck[i][side] = on; });
  else if (verb == "limit_cut")   each([&](int i) { f_.limit_cut[i][side] = on; });
  else if (verb == "home_shift")  each([&](int i) { f_.home_shift[i] = mm; });
  else if (verb == "home_dead")   each([&](int i) { f_.home_dead[i] = on; });
  else if (verb == "enc_cut")     each([&](int i) { f_.enc_cut[i] = on; });
  else if (verb == "jam")         each([&](int i) { f_.jam[i] = n; });
  else if (verb == "brake")       each([&](int i) { f_.brake_ratio[i] = ratio; });
  else if (verb == "alarm")       each([&](int i) { drive_[i].trip(DriveAlarm::OverCurrent); });
  else if (verb == "payload")     { plant_.setPayload(kg, x, y); f_.payload_kg = kg; }
  else if (verb == "estop")       f_.estop = on;
  else if (verb == "power24")     f_.power24_off = !on;
  else if (verb == "arm_stall")   arm_stall_until_ = time() + ms * 1e-3;
  else if (verb == "arm_kill")    f_.arm_dead = on;
  else if (verb == "fpga") {
    f_.fpga_off = !on;
    if (on) boot_at_ = time() + 0.3;
    else    fpga_.setConfigured(false);
  }
  else if (verb == "clear") {
    if (f_.fpga_off) boot_at_ = time() + 0.3;
    f_ = Faults();
    emi_.clear();
    plant_.setPayload(0, 0, 0);
  }
  return true;
}

bool World::emiActive(int axis) const {
  for (const Emi& e : emi_)
    if (e.axis_mask >> axis & 1) return true;
  return false;
}
