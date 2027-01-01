// DE10-Nano 上的執行檔。控制邏輯在 control/，和 PC 模擬用的是同一份原始碼；
// 這裡只負責三件事：映射 FPGA 暫存器、準時呼叫 tick()、把鍵盤命令轉給控制程式。
//
//   sudo ./platform3_arm [platform.ini]
//   ./platform3_arm --sim [platform.ini]    在 PC 上連到 platform3_sim serve，其他和板子上相同
//
// 需要 PREEMPT_RT 核心。建議開機參數加 isolcpus=1，把第二顆核心留給控制迴圈。
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

#include "../link/sim_link.h"

namespace {

class MmapBus : public FpgaBus {
 public:
  bool open() {
    fd_ = ::open("/dev/mem", O_RDWR | O_SYNC);
    if (fd_ < 0) return false;
    void* p = ::mmap(nullptr, regs::kSpan, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, static_cast<off_t>(regs::kBridgeBase));
    base_ = p == MAP_FAILED ? nullptr : static_cast<volatile uint32_t*>(p);
    return base_ != nullptr;
  }
  uint32_t rd(uint32_t off) override { return base_[off / 4]; }
  void     wr(uint32_t off, uint32_t v) override { base_[off / 4] = v; }

 private:
  int fd_ = -1;
  volatile uint32_t* base_ = nullptr;
};

// FPGA 還沒設定好就去讀 bridge，整顆 CPU 會卡住，所以一定要先看狀態
bool fpgaOperating() {
  std::ifstream in("/sys/class/fpga_manager/fpga0/state");
  std::string s;
  std::getline(in, s);
  return s == "operating";
}

SimLink* g_sim = nullptr;             // 加了 --sim 才有，板子上是 nullptr
std::atomic<bool> g_quit{false};      // 要求即時執行緒結束
volatile std::sig_atomic_t g_sigint = 0;

struct Timing { std::atomic<long> worst_late_us{0}, worst_run_us{0}; std::atomic<unsigned long> ticks{0}; } g_timing;

long usBetween(const timespec& a, const timespec& b) {
  return (b.tv_sec - a.tv_sec) * 1000000L + (b.tv_nsec - a.tv_nsec) / 1000;
}

void* realtimeLoop(void* arg) {
  auto* ctl = static_cast<Controller*>(arg);
  timespec next, start, end;
  clock_gettime(CLOCK_MONOTONIC, &next);
  while (!g_quit.load(std::memory_order_relaxed)) {
    next.tv_nsec += 1000000;
    if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; ++next.tv_sec; }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
    clock_gettime(CLOCK_MONOTONIC, &start);
    if (g_sim) g_sim->beginTick(*ctl);
    ctl->tick();
    if (g_sim) g_sim->endTick(*ctl);
    clock_gettime(CLOCK_MONOTONIC, &end);

    const long late = usBetween(next, start), run = usBetween(start, end);
    if (late > g_timing.worst_late_us) g_timing.worst_late_us = late;
    if (run > g_timing.worst_run_us) g_timing.worst_run_us = run;
    ++g_timing.ticks;
    if (late > 2000) next = start;  // 晚太多就重新對時，不連續補跑；FIFO 會在下一次補滿
  }
  return nullptr;
}

// 成功回傳 0，失敗回傳錯誤碼
int startRealtime(pthread_t& th, Controller& ctl) {
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) return errno;
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setinheritsched(&at, PTHREAD_EXPLICIT_SCHED);
  pthread_attr_setschedpolicy(&at, SCHED_FIFO);
  sched_param sp{};
  sp.sched_priority = 80;
  pthread_attr_setschedparam(&at, &sp);
  pthread_attr_setstacksize(&at, 256 * 1024);
  cpu_set_t cpu;
  CPU_ZERO(&cpu);
  CPU_SET(1, &cpu);
  pthread_attr_setaffinity_np(&at, sizeof cpu, &cpu);
  const int e = pthread_create(&th, &at, realtimeLoop, &ctl);
  pthread_attr_destroy(&at);
  return e;
}

void printStatus(const Controller& ctl) {
  const Telemetry t = ctl.telemetry();
  std::printf("狀態 %s  故障 %s  FIFO %u  最晚 %ld µs  最久 %ld µs\n", name(t.state), name(t.fault), t.fifo,
              g_timing.worst_late_us.load(), g_timing.worst_run_us.load());
  for (int i = 0; i < regs::kAxes; ++i)
    std::printf("  第 %d 軸  命令 %9.3f  編碼器 %9.3f mm  濾掉的毛刺 %u  反轉 %u\n", i + 1, t.cmd_mm[i], t.enc_mm[i],
                t.enc_rej[i], t.enc_rev[i]);
}

}  // namespace

int main(int argc, char** argv) {
  const bool use_sim = argc > 1 && !std::strcmp(argv[1], "--sim");
  if (use_sim) { --argc; ++argv; }
  ControlParams params;
  std::string err;
  const char* ini = argc > 1 ? argv[1] : "platform.ini";
  if (!loadIni(ini, "control", bindParams(params), err) || !(err = checkParams(params)).empty()) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  MmapBus board;
  static SimLink sim;
  if (use_sim) {
    if (!sim.open(kRealtimeMailbox, err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 2; }
    for (int i = 0; i < 100 && sim.rd(regs::ID) == 0; ++i) usleep(20000);  // 等模擬的 FPGA 載入
    g_sim = &sim;
  } else {
    if (!fpgaOperating()) {
      std::fprintf(stderr, "FPGA 還沒載入（/sys/class/fpga_manager/fpga0/state 不是 operating）。在 PC 上接模擬器要加 --sim\n");
      return 2;
    }
    if (!board.open()) { std::perror("無法映射 FPGA 暫存器，要用 root 執行"); return 2; }
  }
  FpgaBus& bus = use_sim ? static_cast<FpgaBus&>(sim) : board;
  if (bus.rd(regs::ID) != regs::kId || bus.rd(regs::VERSION) != regs::kVersion) {
    std::fprintf(stderr, "FPGA 的 ID 或版本和 common/fpga_regs.h 對不上\n");
    return 2;
  }

  static Controller ctl(bus, params);
  pthread_t th;
  int e = startRealtime(th, ctl);
  if (e != 0 && use_sim) {
    std::printf("沒有即時排程的權限，改用一般優先權，時間比較不準（加 sudo 就有）\n");
    munlockall();  // 一般使用者能鎖住的記憶體很少，不放掉的話連執行緒的堆疊都配不出來
    e = pthread_create(&th, nullptr, realtimeLoop, &ctl);
  }
  if (e != 0) { std::fprintf(stderr, "無法建立即時執行緒：%s\n", std::strerror(e)); return 2; }
  std::signal(SIGINT, [](int) { g_sigint = 1; });
  std::setvbuf(stdin, nullptr, _IONBF, 0);  // 用 poll() 等輸入，所以不能有緩衝，不然一次貼上的後面幾行會卡在裡面
  std::printf("%s\nstatus 看目前狀態，quit 結束\n", Controller::help());

  // 這條執行緒不是即時的：讀鍵盤、印事件。接模擬器時，命令和事件要經過 SimLink，畫面才看得到
  auto post = [&](const char* s) { return use_sim ? sim.post(s) : ctl.post(s); };
  auto next_event = [&](Event& ev) { return use_sim ? sim.poll(ev) : ctl.poll(ev); };
  bool leaving = false;
  char line[128];
  while (!g_quit) {
    Event ev;
    char buf[200];
    while (next_event(ev)) { describe(ev, buf, sizeof buf); std::printf("%9.3f  %s\n", ev.tick * 1e-3, buf); }
    if (use_sim && sim.gone()) { std::printf("模擬器結束了\n"); g_quit = true; }
    std::fflush(stdout);

    pollfd pf{STDIN_FILENO, POLLIN, 0};
    if (!leaving && ::poll(&pf, 1, 50) > 0) {
      if (!std::fgets(line, sizeof line, stdin)) g_sigint = 1;
      else {
        line[std::strcspn(line, "\r\n")] = '\0';
        if (!std::strcmp(line, "status")) printStatus(ctl);
        else if (!std::strcmp(line, "quit")) g_sigint = 1;
        else if (*line && !post(line)) std::printf("命令太長或佇列滿了\n");
      }
    }
    // 結束前先停下來、關伺服。就算這裡沒做完，FPGA 的看門狗也會接手停機
    if (g_sigint) {
      leaving = true;
      const State s = ctl.telemetry().state;
      if (s == State::Moving || s == State::Homing) post("stop");
      else if (s == State::Ready || s == State::Idle) post("disable");
      else if (s == State::Disabled || s == State::Fault || s == State::Boot) g_quit = true;
      usleep(300000);
    }
  }
  pthread_join(th, nullptr);
  return 0;
}
