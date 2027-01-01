#pragma once
// 控制程式和模擬器分成兩個行程時，中間共用的一塊記憶體。只支援 Linux。
//
// 規則只有一條：turn 指到誰，誰才能碰其他欄位，用完把 turn 交給對方。
// 任何時刻只有一邊在用，所以資料欄位不需要另外上鎖。
//
//   鎖步      模擬器送 Tick → 控制程式跑一次 tick()，每次讀寫暫存器都來回一趟 → 送 Done
//   真實時間  控制程式照自己的時鐘跑 tick()，每次讀寫一樣來回一趟 → 送 Done
#include <atomic>
#include <cstdint>
#include <string>
#include <type_traits>

#include "../control/controller.h"

// platform3_sim serve 開的信箱放在這裡，platform3_arm --sim 到這裡找它
constexpr const char* kRealtimeMailbox = "/dev/shm/platform3";

struct Mailbox {
  enum Side : uint32_t { Sim, Ctl };
  enum Op : uint32_t {
    Answer,             // 模擬器 → 控制程式：讀寫做完了，val 是讀到的值
    Tick, Exit,         // 模擬器 → 控制程式，只有鎖步用
    Read, Write, Done,  // 控制程式 → 模擬器。Done：這一次 tick() 做完了，telemetry 和 event 是結果
    Hello,              // 控制程式 → 模擬器，只有真實時間用：剛連上，val 是行程編號
  };
  static constexpr uint32_t kMagic = 0x504C3303;  // 欄位的意思改了就換一個
  static constexpr uint32_t kMaxCommands = 16, kMaxEvents = 64;

  uint32_t magic = kMagic, size = sizeof(Mailbox);  // 對不上就是兩邊編的版本不同
  uint32_t realtime = 0;
  std::atomic<uint32_t> turn{Sim};
  std::atomic<uint32_t> asleep[2]{};

  uint32_t op = Answer, off = 0, val = 0;
  uint32_t n_commands = 0, n_events = 0;
  char     command[kMaxCommands][80] = {};  // 每次交給控制程式時都會重設，不會留下舊命令
  Event    event[kMaxEvents];
  Telemetry     telemetry;
  ControlParams params;  // 鎖步時由模擬器給，情境的 set control.xxx 才有效；真實時間時控制程式自己讀設定檔
};
static_assert(std::atomic<uint32_t>::is_always_lock_free && sizeof(std::atomic<uint32_t>) == 4, "turn 要能當 futex 用");
static_assert(std::is_trivially_copyable<Telemetry>::value && std::is_trivially_copyable<Event>::value &&
              std::is_trivially_copyable<ControlParams>::value, "跨行程的資料不能有指標");

// 信箱的其中一端。行程結束時，不管是正常結束、當掉還是被強制結束，對方都看得到
class MailboxPort {
 public:
  explicit MailboxPort(Mailbox::Side me) : me_(me) {}
  ~MailboxPort();
  MailboxPort(const MailboxPort&) = delete;
  MailboxPort& operator=(const MailboxPort&) = delete;

  bool create(const char* path, bool realtime, std::string& err);  // 模擬器用。path 是 nullptr 就不留檔名
  bool attach(const char* path, std::string& err);                 // 控制程式用
  std::string path() const;                                        // 另一個行程可以用的路徑

  Mailbox* operator->() const { return box_; }
  void handOver();                // 交給對方，必要時叫醒它
  bool wait(int timeout_ms);      // 等到輪到自己，逾時回傳 false
  bool peerAlive() const;

 private:
  const Mailbox::Side me_;
  int      fd_ = -1;
  Mailbox* box_ = nullptr;
};
