#pragma once
// 模擬器眼中的控制程式。它可以在同一個行程（預設），也可以在另一個行程（split_control.h）。
#include <string>

#include "../control/controller.h"

class ControlLink {
 public:
  virtual ~ControlLink() = default;
  virtual void      tick() = 0;                     // 模擬的 ARM 時鐘到了，做一次 tick()
  virtual bool      post(const char* command) = 0;  // 太長、佇列滿了或沒有連線時回傳 false
  virtual bool      poll(Event& e) = 0;
  virtual Telemetry telemetry() const = 0;
  virtual bool      connected() const { return true; }
  virtual bool      notice(std::string&) { return false; }  // 連線、斷線這類要寫進事件記錄的話
};

// 同一個行程：直接呼叫
class LocalControl : public ControlLink {
 public:
  LocalControl(FpgaBus& bus, const ControlParams& p) : ctl_(bus, p) {}
  void      tick() override { ctl_.tick(); }
  bool      post(const char* command) override { return ctl_.post(command); }
  bool      poll(Event& e) override { return ctl_.poll(e); }
  Telemetry telemetry() const override { return ctl_.telemetry(); }

 private:
  Controller ctl_;
};
