#pragma once
// 一次模擬：一個世界 + 一份控制程式，外加事件記錄、CSV 與判斷式。
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "../control/controller.h"
#include "world.h"

struct Config {
  ControlParams control;
  SimParams     sim;
  bool load(const std::string& ini, std::string& err);
  // key 寫成 control.xxx 或 sim.xxx
  bool set(const std::string& key, const std::string& value, std::string& err);
};

class Session {
 public:
  explicit Session(const Config& c);
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  void stepMs();
  bool openCsv(const std::string& path);

  void note(const std::string& s);  // 寫進事件記錄
  struct Line { double t; std::string text; };
  const std::vector<Line>& log() const { return log_; }

  double trueAtTick(int i) const { return at_tick_[i]; }
  bool   hasReference() const { return ever_homed_ && ctl.telemetry().state != State::Homing; }

  void mark();  // 記下目前位置，並把各項峰值歸零
  // 判斷式：<變數> <運算子> <值>，值可以用 | 列出多個。變數列表見 README
  bool eval(const std::string& expr, bool& result, std::string& err) const;

  World      world;
  Controller ctl;

 private:
  bool lookup(const std::string& var, double& num, std::string& str, bool& is_str) const;
  void writeCsv();
  std::vector<Line> log_;
  std::FILE* csv_ = nullptr;
  bool   ever_homed_ = false;
  double at_tick_[3] = {};  // ARM 讀計數那一刻的真實位置，和編碼器位置相減才有意義
  double mark_[3] = {}, peak_contact_[3] = {}, peak_err_[3] = {}, peak_tilt_ = 0;
};
