#include "params.h"

#include <cstdlib>
#include <fstream>

#include "../common/fpga_regs.h"
#include "kinematics.h"

#define D(name) {#name, &p.name, nullptr}
#define I(name) {#name, nullptr, &p.name}
std::vector<ParamRef> bindParams(ControlParams& p) {
  return {D(x1_mm), D(y1_mm), D(x2_mm), D(y2_mm), D(x3_mm), D(y3_mm),
          D(lead_mm), I(counts_per_rev),
          D(soft_min_mm), D(soft_max_mm), D(tilt_max_deg), D(v_max), D(a_max), D(j_max),
          D(home_fast), D(home_slow), D(home_acc), D(home_z_mm), D(home_timeout_s),
          I(fifo_target), I(wdt_ms), I(stop_ms), I(di_filter_us), I(enc_filter_ck), I(z_filter_ck),
          I(step_high_ck), I(dir_setup_ck), D(fe_limit_mm),
          D(stall_v_min), I(stall_ms), D(fe_base_mm), D(fe_per_speed_ms), I(enc_noise_warn), I(enc_noise_fault),
          D(enc_drift_warn), D(enc_drift_fault), D(pulse_drift_warn), D(pulse_drift_fault)};
}
#undef D
#undef I

bool setParam(const std::vector<ParamRef>& refs, const std::string& key, const std::string& value) {
  char* end = nullptr;
  const double v = std::strtod(value.c_str(), &end);
  if (end == value.c_str() || *end != '\0') return false;
  for (const auto& r : refs) {
    if (key != r.key) continue;
    if (r.d) *r.d = v;
    else     *r.i = static_cast<int>(v);
    return true;
  }
  return false;
}

std::string checkParams(const ControlParams& p) {
  const double x[3] = {p.x1_mm, p.x2_mm, p.x3_mm}, y[3] = {p.y1_mm, p.y2_mm, p.y3_mm};
  if (!Kinematics().init(x, y)) return "三支缸的位置共線，無法換算姿態";
  if (p.lead_mm <= 0 || p.counts_per_rev <= 0) return "lead_mm 和 counts_per_rev 要大於 0";
  if (p.v_max <= 0 || p.a_max <= 0 || p.j_max <= 0) return "v_max、a_max、j_max 要大於 0";
  if (p.soft_min_mm >= p.soft_max_mm) return "soft_min_mm 要小於 soft_max_mm";
  if (p.fifo_target < 2 || p.fifo_target > regs::kFifoDepth - 2) return "fifo_target 要在 2 到 14 之間";
  // 最高速時每個計數（脈波）持續多少時脈。A/B 每個電位維持兩格，Z 只有一格
  const double ck = regs::kClockHz / (p.v_max * p.countsPerMm());
  auto limit = [](const char* key, double max) {
    return std::string(key) + " 太長，最高速時訊號會收不到，要小於 " + std::to_string(static_cast<int>(max));
  };
  if (p.enc_filter_ck > ck)       return limit("enc_filter_ck", ck);
  if (p.z_filter_ck > ck / 2)     return limit("z_filter_ck", ck / 2);
  if (p.step_high_ck > ck / 2)    return limit("step_high_ck", ck / 2);
  return "";
}

static std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r\n");
  if (a == std::string::npos) return "";
  return s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}

bool loadIni(const std::string& path, const std::string& section,
             const std::vector<ParamRef>& refs, std::string& err) {
  std::ifstream in(path);
  if (!in) { err = "打不開設定檔 " + path; return false; }
  std::string line, cur;
  for (int n = 1; std::getline(in, line); ++n) {
    line = trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    if (line.front() == '[' && line.back() == ']') { cur = line.substr(1, line.size() - 2); continue; }
    if (cur != section) continue;
    const auto eq = line.find('=');
    if (eq == std::string::npos ||
        !setParam(refs, trim(line.substr(0, eq)), trim(line.substr(eq + 1)))) {
      err = path + " 第 " + std::to_string(n) + " 行看不懂：" + line;
      return false;
    }
  }
  return true;
}
