#pragma once
// 控制程式在另一個行程。只支援 Linux，在其他系統上會說明原因並回傳失敗。
#include <memory>
#include <string>

#include "control_link.h"

// ---- 鎖步 ----
// tick() 叫控制行程做一次，做完才返回。這段期間模擬時間是停住的，
// 所以結果和同一個行程完全相同，控制行程停在中斷點時也不會觸發看門狗。

// 找到控制行程的執行檔。exe 空白時用和自己同一個目錄的 platform3_ctl
bool findControlExe(std::string& exe, std::string& err);
std::unique_ptr<ControlLink> startLockstep(FpgaBus& bus, const ControlParams& params, const std::string& exe);

// ---- 真實時間 ----
// 控制程式照自己的時鐘跑，隨時會來讀寫暫存器。用一條專門的執行緒回答它：
// wait() 等到有事要做，再用 answer() 做一件。除了 wait()，其他都要先鎖好模擬的狀態才能呼叫。
class RealtimeLink : public ControlLink {
 public:
  enum class Got { Access, TickDone, Connected };
  virtual bool wait(int timeout_ms) = 0;
  virtual Got  answer(FpgaBus& bus) = 0;
  virtual void checkPeer() = 0;  // 沒事做的時候看一下控制程式還在不在
};
// path 是給測試用的，平常用預設的位置
std::unique_ptr<RealtimeLink> openRealtime(std::string& err, const char* path = nullptr);
// 目前這條執行緒改用即時排程，沒有權限時回傳 false。FPGA 在板子上是硬體，不會被其他程式耽擱，
// 所以扮演它的執行緒要優先；但比控制程式（80）低，兩邊擠在同一顆核心時才不會擋住它
bool useRealtimePriority();
