#pragma once
// 控制行程這一側。對 Controller 來說它就是 FPGA：讀寫暫存器會送到模擬行程去做。
//
// 每次 tick() 的前後各呼叫一次：
//   sim.beginTick(ctl);   收下畫面或情境送來的命令
//   ctl.tick();
//   sim.endTick(ctl);     交出狀態和事件
#include <atomic>
#include <string>

#include "mailbox.h"

class SimLink : public FpgaBus {
 public:
  bool open(const char* path, std::string& err);

  uint32_t rd(uint32_t off) override { return ask(Mailbox::Read, off, 0); }
  void     wr(uint32_t off, uint32_t v) override { ask(Mailbox::Write, off, v); }

  bool beginTick(Controller& ctl);  // 鎖步時會等模擬器叫下一次。模擬器結束了回傳 false
  void endTick(Controller& ctl);
  bool gone() const { return gone_; }  // 模擬器結束了。之後讀到的都是 0，和 FPGA 沒載入一樣
  const ControlParams& params() const { return box_->params; }

  // 給終端機用，從 tick() 以外的那條執行緒呼叫。命令和事件都只由跑 tick() 的執行緒交給 Controller，
  // 因為它的佇列只允許一個生產者、一個消費者
  bool post(const char* command);
  bool poll(Event& e) { return shown_.pop(e); }

 private:
  bool     mine();
  uint32_t ask(uint32_t op, uint32_t off, uint32_t val);

  struct Line { char s[80]; };
  MailboxPort       box_{Mailbox::Ctl};
  std::atomic<bool> gone_{false};
  Ring<Line, 16>    typed_;
  Ring<Event, 256>  shown_;
};
