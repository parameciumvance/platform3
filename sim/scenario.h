#pragma once
// 情境腳本。一行一個動作，# 後面是註解：
//   title <說明>
//   set <control.xxx|sim.xxx> <值>     改參數，要寫在最前面
//   do <控制命令>                       例如 do move 150 0 0
//   inject <故障>                       例如 inject estop on=1
//   sleep <秒>
//   wait <判斷式> <逾時秒數>             等到成立，逾時算失敗
//   expect <判斷式>                     現在就要成立
//   mark                               記下位置、峰值歸零
#include <string>
#include <vector>

#include "session.h"

struct Scenario {
  struct Step { std::string verb, arg; double sec = 0; int line = 0; };
  std::string title;
  std::vector<std::pair<std::string, std::string>> sets;
  std::vector<Step> steps;
  bool load(const std::string& path, std::string& err);
};

// 每 1 ms 呼叫一次 poll()，可以和即時畫面一起跑
class ScenarioPlayer {
 public:
  enum Status { Running, Passed, Failed };
  ScenarioPlayer(const Scenario& sc, Session& s) : sc_(sc), s_(s) {}
  Status poll();
  const std::string& why() const { return why_; }
  int checks() const { return checks_; }

 private:
  Status fail(const Scenario::Step& st, const std::string& msg);
  Scenario sc_;
  Session& s_;
  size_t at_ = 0;
  double entered_ = -1;
  int    checks_ = 0;
  Status status_ = Running;
  std::string why_;
};
