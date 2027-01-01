#include "session.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

#include "split_control.h"

namespace { constexpr double kDeg = 3.14159265358979323846 / 180; }

bool Config::load(const std::string& ini, std::string& err) {
  if (!loadIni(ini, "control", bindParams(control), err)) return false;
  // 真實世界的幾何預設和控制程式的設定一致；[sim] 另外寫才會不同（用來模擬設定填錯）
  const ControlParams& c = control;
  sim.x1_mm = c.x1_mm; sim.y1_mm = c.y1_mm;
  sim.x2_mm = c.x2_mm; sim.y2_mm = c.y2_mm;
  sim.x3_mm = c.x3_mm; sim.y3_mm = c.y3_mm;
  sim.lead_mm = c.lead_mm;
  sim.counts_per_rev = c.counts_per_rev;
  return loadIni(ini, "sim", bindParams(sim), err);
}

bool Config::set(const std::string& key, const std::string& value, std::string& err) {
  const bool ok = key.rfind("control.", 0) == 0 ? setParam(bindParams(control), key.substr(8), value)
                : key.rfind("sim.", 0) == 0     ? setParam(bindParams(sim), key.substr(4), value)
                                                : false;
  if (!ok) err = "沒有這個參數或值不是數字：" + key + " " + value;
  return ok;
}

static std::unique_ptr<ControlLink> makeControl(FpgaBus& bus, const Config& c) {
  if (c.ctl_exe.empty()) return std::make_unique<LocalControl>(bus, c.control);
  return startLockstep(bus, c.control, c.ctl_exe);
}

Session::Session(const Config& c, ControlLink* external)
    : world(c.sim), tap_(world), own_(external ? nullptr : makeControl(tap_, c)), ctl(external ? *external : *own_),
      stale_(external ? 50e-3 : 2.5e-3) {
  if (!external) world.setArm([this] { ctl.tick(); tickDone(); });
  mark();
}
Session::~Session() { if (csv_) std::fclose(csv_); }

void Session::tickDone() {
  std::copy(tap_.mm, tap_.mm + 3, at_tick_);
  at_tick_t_ = tap_.t;
}

void Session::note(const std::string& s) { log_.push_back({world.time(), s}); }

void Session::mark() {
  for (int i = 0; i < 3; ++i) {
    mark_[i] = world.positionMm(i);
    peak_contact_[i] = peak_err_[i] = 0;
  }
  peak_tilt_ = 0;
}

void Session::stepMs() {
  for (int k = 0; k < FpgaModel::kStepsPerMs; ++k) {
    world.step();
    for (int i = 0; i < 3; ++i) peak_contact_[i] = std::max(peak_contact_[i], std::fabs(world.contactN(i)));
  }
  const Telemetry t = ctl.telemetry();
  peak_tilt_ = std::max(peak_tilt_, Kinematics::tilt(world.pose()) / kDeg);
  ever_homed_ = ever_homed_ || t.homed;
  if (t.homed)
    for (int i = 0; i < 3; ++i) peak_err_[i] = std::max(peak_err_[i], std::fabs(at_tick_[i] - t.enc_mm[i]));
  Event e;
  char buf[200];
  for (std::string s; ctl.notice(s);) note(s);
  while (ctl.poll(e)) { describe(e, buf, sizeof buf); note(buf); }
  if (csv_) writeCsv();
}

bool Session::openCsv(const std::string& path) {
  csv_ = std::fopen(path.c_str(), "w");
  if (!csv_) return false;
  std::fprintf(csv_, "t,state,fault,z,roll,pitch,tilt");
  for (int i = 1; i <= 3; ++i)
    std::fprintf(csv_, ",cmd%d,enc%d,true%d,torque%d,contact%d,brake%d,enc_err%d,enc_rej%d,enc_rev%d", i, i, i, i, i, i, i, i, i);
  std::fprintf(csv_, "\n");
  return true;
}

void Session::writeCsv() {
  const Telemetry t = ctl.telemetry();
  const Pose p = world.pose();
  std::fprintf(csv_, "%.3f,%s,%s,%.4f,%.5f,%.5f,%.5f", world.time(), name(t.state), name(t.fault), p.z,
               p.roll / kDeg, p.pitch / kDeg, Kinematics::tilt(p) / kDeg);
  for (int i = 0; i < 3; ++i)
    std::fprintf(csv_, ",%.4f,%.4f,%.4f,%.1f,%.0f,%d,%u,%u,%u", t.cmd_mm[i], t.enc_mm[i], truePos(i),
                 world.torquePercent(i), world.contactN(i), world.brakeClosed(i) ? 1 : 0, t.enc_err[i], t.enc_rej[i], t.enc_rev[i]);
  std::fprintf(csv_, "\n");
}

bool Session::lookup(const std::string& var, double& num, std::string& str, bool& is_str) const {
  const Telemetry t = ctl.telemetry();
  is_str = false;
  if (var == "state") { str = name(t.state); return is_str = true; }
  if (var == "fault") { str = name(t.fault); return is_str = true; }
  if (var == "homed") { num = t.homed; return true; }
  if (var == "fault_axis") { num = t.fault_axis + 1; return true; }
  if (var == "t") { num = world.time(); return true; }
  if (var == "tilt") { num = Kinematics::tilt(world.pose()) / kDeg; return true; }
  if (var == "peak_tilt") { num = peak_tilt_; return true; }
  if (var == "z") { num = world.pose().z; return true; }
  if (var == "roll") { num = world.pose().roll / kDeg; return true; }
  if (var == "pitch") { num = world.pose().pitch / kDeg; return true; }
  if (var == "di_rej") { num = t.di_rej; return true; }
  if (var == "outputs") { num = world.outputsOn(); return true; }
  if (var == "warn_noise") { num = (t.warnings >> Event::WarnEncoderNoise) & 1; return true; }
  if (var == "warn_drift") { num = (t.warnings >> Event::WarnEncoderDrift) & 1; return true; }
  if (var == "warn_pulse") { num = (t.warnings >> Event::WarnPulseDrift) & 1; return true; }
  if (var == "warn_slip") { num = (t.warnings >> Event::WarnBrakeSlip) & 1; return true; }

  if (var.size() < 2) return false;
  const int i = var.back() - '1';
  if (i < 0 || i > 2) return false;
  const std::string k = var.substr(0, var.size() - 1);
  if (k == "q") num = world.positionMm(i);
  else if (k == "v") num = world.velocity(i);
  else if (k == "moved") num = std::fabs(world.positionMm(i) - mark_[i]);
  else if (k == "drop") num = mark_[i] - world.positionMm(i);
  else if (k == "contact") num = std::fabs(world.contactN(i));
  else if (k == "peak_contact") num = peak_contact_[i];
  else if (k == "err") num = at_tick_[i] - t.enc_mm[i];
  else if (k == "peak_err") num = peak_err_[i];
  else if (k == "fe") num = t.cmd_mm[i] - t.enc_mm[i];
  else if (k == "torque") num = world.torquePercent(i);
  else if (k == "brake") num = world.brakeClosed(i);
  else if (k == "enc_err") num = t.enc_err[i];
  else if (k == "enc_rej") num = t.enc_rej[i];
  else if (k == "enc_rev") num = t.enc_rev[i];
  else return false;
  return true;
}

bool Session::eval(const std::string& expr, bool& result, std::string& err) const {
  std::istringstream in(expr);
  std::string var, op, val, extra, str;
  in >> var >> op >> val;
  if (val.empty() || (in >> extra)) { err = "判斷式要寫成「變數 運算子 值」：" + expr; return false; }
  double num = 0;
  bool is_str = false;
  if (!lookup(var, num, str, is_str)) { err = "沒有這個變數：" + var; return false; }
  if (is_str) {
    bool any = false;
    std::istringstream vs(val);
    for (std::string v; std::getline(vs, v, '|');) any = any || v == str;
    if (op == "==") result = any;
    else if (op == "!=") result = !any;
    else { err = var + " 只能用 == 或 !="; return false; }
    return true;
  }
  char* end = nullptr;
  const double v = std::strtod(val.c_str(), &end);
  if (*end) { err = "不是數字：" + val; return false; }
  if (op == "<") result = num < v;
  else if (op == "<=") result = num <= v;
  else if (op == ">") result = num > v;
  else if (op == ">=") result = num >= v;
  else if (op == "==") result = std::fabs(num - v) < 1e-9;
  else if (op == "!=") result = std::fabs(num - v) >= 1e-9;
  else { err = "不認得的運算子：" + op; return false; }
  return true;
}
