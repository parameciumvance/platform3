#include "scenario.h"

#include <cstdlib>
#include <fstream>

namespace {
std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r\n");
  return a == std::string::npos ? "" : s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}
}  // namespace

bool Scenario::load(const std::string& path, std::string& err) {
  std::ifstream in(path);
  if (!in) { err = "打不開 " + path; return false; }
  std::string raw;
  for (int n = 1; std::getline(in, raw); ++n) {
    const std::string line = trim(raw.substr(0, raw.find('#')));
    if (line.empty()) continue;
    const auto sp = line.find(' ');
    Step st;
    st.verb = line.substr(0, sp);
    st.arg = sp == std::string::npos ? "" : trim(line.substr(sp));
    st.line = n;
    const std::string where = path + " 第 " + std::to_string(n) + " 行：";
    if (st.verb == "title") { title = st.arg; continue; }
    if (st.verb == "set") {
      const auto k = st.arg.find(' ');
      if (!steps.empty()) { err = where + "set 要寫在其他動作前面"; return false; }
      if (k == std::string::npos) { err = where + "set 要有名稱和值"; return false; }
      sets.emplace_back(st.arg.substr(0, k), trim(st.arg.substr(k)));
      continue;
    }
    if (st.verb == "sleep") {
      st.sec = std::atof(st.arg.c_str());
    } else if (st.verb == "wait") {
      const auto k = st.arg.rfind(' ');
      if (k == std::string::npos) { err = where + "wait 最後要寫逾時秒數"; return false; }
      st.sec = std::atof(st.arg.c_str() + k + 1);
      st.arg = trim(st.arg.substr(0, k));
      if (st.sec <= 0) { err = where + "wait 最後要寫逾時秒數"; return false; }
    } else if (st.verb != "do" && st.verb != "inject" && st.verb != "expect" && st.verb != "mark") {
      err = where + "不認得 " + st.verb;
      return false;
    }
    steps.push_back(st);
  }
  return true;
}

ScenarioPlayer::Status ScenarioPlayer::fail(const Scenario::Step& st, const std::string& msg) {
  why_ = "第 " + std::to_string(st.line) + " 行 " + st.verb + " " + st.arg + "：" + msg;
  s_.note("情境失敗：" + why_);
  return status_ = Failed;
}

ScenarioPlayer::Status ScenarioPlayer::poll() {
  std::string err;
  while (status_ == Running) {
    if (at_ == sc_.steps.size()) {
      s_.note("情境通過，共檢查 " + std::to_string(checks_) + " 項");
      return status_ = Passed;
    }
    const Scenario::Step& st = sc_.steps[at_];
    const double now = s_.world.time();
    if (entered_ < 0) entered_ = now;
    if (st.verb == "do") {
      s_.note("命令：" + st.arg);
      if (!s_.ctl.post(st.arg.c_str())) return fail(st, s_.ctl.connected() ? "命令佇列滿了" : "控制行程已經結束");
    } else if (st.verb == "inject") {
      s_.note("注入：" + st.arg);
      if (!s_.world.inject(st.arg, err)) return fail(st, err);
    } else if (st.verb == "sleep") {
      if (now - entered_ < st.sec - 1e-9) return Running;
    } else if (st.verb == "mark") {
      s_.mark();
    } else {
      bool ok = false;
      if (!s_.eval(st.arg, ok, err)) return fail(st, err);
      if (!ok) {
        if (st.verb == "expect") return fail(st, "不成立");
        if (now - entered_ >= st.sec) return fail(st, "逾時");
        return Running;
      }
      ++checks_;
    }
    ++at_;
    entered_ = -1;
  }
  return status_;
}
