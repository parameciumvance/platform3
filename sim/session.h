#pragma once
// 一次模擬：一個世界 + 一份控制程式，外加事件記錄、CSV 與判斷式。
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "control_link.h"
#include "world.h"

struct Config {
  ControlParams control;
  SimParams     sim;
  std::string   ctl_exe;  // 空白：控制程式在同一個行程。否則是鎖步模式要啟動的控制行程
  bool load(const std::string& ini, std::string& err);
  // key 寫成 control.xxx 或 sim.xxx
  bool set(const std::string& key, const std::string& value, std::string& err);
};

class Session {
 public:
  // external：真實時間模式，控制程式在外面自己跑，由呼叫的人把它的讀寫轉到 bus()
  explicit Session(const Config& c, ControlLink* external = nullptr);
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  void stepMs();
  bool openCsv(const std::string& path);

  void note(const std::string& s);  // 寫進事件記錄
  struct Line { double t; std::string text; };
  const std::vector<Line>& log() const { return log_; }

  // 真實位置，給畫面和 CSV 用。控制程式有在跑時取它讀計數的那一刻，這樣才能和編碼器讀數相減；
  // 它停了就用現在的位置
  double truePos(int i) const { return world.time() - at_tick_t_ < stale_ ? at_tick_[i] : world.positionMm(i); }
  bool   hasReference() const { return ever_homed_ && ctl.telemetry().state != State::Homing; }

  // 真實時間模式用
  FpgaBus& bus() { return tap_; }
  void tickDone();          // 控制程式做完一次 tick()
  void controlRestarted() { ever_homed_ = false; }  // 換了一個控制程式，它還不知道座標

  void mark();  // 記下目前位置，並把各項峰值歸零
  // 判斷式：<變數> <運算子> <值>，值可以用 | 列出多個。變數列表見 README
  bool eval(const std::string& expr, bool& result, std::string& err) const;

  World world;

 private:
  // 控制程式寫 SNAP 鎖存計數的同一刻，也記下真實位置
  struct Tap : FpgaBus {
    explicit Tap(World& world) : w(world) {}
    uint32_t rd(uint32_t off) override { return w.fpga().rd(off); }
    void     wr(uint32_t off, uint32_t v) override {
      if (off == regs::SNAP) {
        for (int i = 0; i < 3; ++i) mm[i] = w.positionMm(i);
        t = w.time();
      }
      w.fpga().wr(off, v);
    }
    World& w;
    double mm[3] = {}, t = -1;
  } tap_;
  std::unique_ptr<ControlLink> own_;

 public:
  ControlLink& ctl;

 private:
  bool lookup(const std::string& var, double& num, std::string& str, bool& is_str) const;
  void writeCsv();
  std::vector<Line> log_;
  std::FILE* csv_ = nullptr;
  bool   ever_homed_ = false;
  double at_tick_[3] = {}, at_tick_t_ = -1;  // 控制程式最近一次讀計數那一刻的真實位置、時間
  const double stale_;                       // 超過這段時間沒有新的，就當作控制程式停了
  double mark_[3] = {}, peak_contact_[3] = {}, peak_err_[3] = {}, peak_tilt_ = 0;
};
