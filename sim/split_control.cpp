#include "split_control.h"

#ifndef __linux__

static const char* const kNotHere = "控制程式和模擬器分成兩個行程的模式只支援 Linux";
bool findControlExe(std::string&, std::string& err) { err = kNotHere; return false; }
std::unique_ptr<ControlLink> startLockstep(FpgaBus&, const ControlParams&, const std::string&) { return nullptr; }
std::unique_ptr<RealtimeLink> openRealtime(std::string& err, const char*) { err = kNotHere; return nullptr; }
bool useRealtimePriority() { return false; }

#else

#include <pthread.h>
#include <sched.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <deque>

#include "../link/mailbox.h"

namespace {

// 兩種模式共用：命令、事件、狀態的收發，以及代替控制程式讀寫一次暫存器
template <class Base>
class Split : public Base {
 public:
  bool post(const char* command) override {
    const bool ok = this->connected() && std::strlen(command) < sizeof box_->command[0] &&
                    commands_.size() < Mailbox::kMaxCommands;
    if (ok) commands_.emplace_back(command);
    return ok;
  }
  bool      poll(Event& e) override { return pop(events_, e); }
  bool      notice(std::string& s) override { return pop(notices_, s); }
  Telemetry telemetry() const override { return telemetry_; }

 protected:
  void giveCommands() {
    box_->n_commands = 0;
    for (std::string c; pop(commands_, c);) std::strcpy(box_->command[box_->n_commands++], c.c_str());
  }
  void takeReport() {
    telemetry_ = box_->telemetry;
    events_.insert(events_.end(), box_->event, box_->event + std::min(box_->n_events, Mailbox::kMaxEvents));
  }
  void access(FpgaBus& bus) {
    if (box_->op == Mailbox::Read) box_->val = bus.rd(box_->off);
    else if (box_->op == Mailbox::Write) bus.wr(box_->off, box_->val);
  }
  template <class T>
  static bool pop(std::deque<T>& q, T& out) {
    if (q.empty()) return false;
    out = q.front();
    q.pop_front();
    return true;
  }

  MailboxPort box_{Mailbox::Sim};
  Telemetry   telemetry_;
  std::deque<std::string> commands_, notices_;
  std::deque<Event>       events_;
};

class Lockstep : public Split<ControlLink> {
 public:
  Lockstep(FpgaBus& bus, const ControlParams& params, const std::string& exe) : bus_(bus) {
    std::string err;
    if (!box_.create(nullptr, false, err)) { notices_.push_back(err); return; }
    box_->params = params;
    const std::string path = box_.path();
    pid_ = ::fork();
    if (pid_ == 0) {
      // 不要把網頁的連線之類的檔案帶過去，否則這邊關掉了，瀏覽器也不會知道
      for (int fd = 3; fd < 1024; ++fd) ::close(fd);
      ::execl(exe.c_str(), exe.c_str(), path.c_str(), static_cast<char*>(nullptr));
      ::_exit(127);
    }
    if (pid_ < 0) notices_.push_back(std::string("無法啟動控制行程：") + std::strerror(errno));
  }
  ~Lockstep() override {
    if (pid_ <= 0) return;
    box_->op = Mailbox::Exit;
    box_.handOver();
    while (::waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
  }
  bool connected() const override { return pid_ > 0; }

  void tick() override {
    if (pid_ <= 0) return;  // 控制行程不在了，接下來由 FPGA 的看門狗接手
    giveCommands();
    box_->op = Mailbox::Tick;
    for (box_.handOver(); answered(); box_.handOver()) {
      if (box_->op == Mailbox::Done) { takeReport(); return; }
      access(bus_);
      box_->op = Mailbox::Answer;
    }
  }

 private:
  // 等控制行程交回來。它停在中斷點時會一直等，行程結束了才放棄
  bool answered() {
    while (!box_.wait(100)) {
      int st = 0;
      if (::waitpid(pid_, &st, WNOHANG) != pid_) continue;
      pid_ = 0;
      notices_.push_back("控制行程意外結束（" + (WIFSIGNALED(st) ? "訊號 " + std::to_string(WTERMSIG(st))
                                                              : "結束碼 " + std::to_string(WEXITSTATUS(st))) + "）");
      return false;
    }
    return true;
  }
  FpgaBus& bus_;
  pid_t    pid_ = 0;
};

// 結束時把檔案刪掉。用 sudo 跑過一次之後若留著，一般使用者就開不起來了
char g_mailbox[256];
void removeMailbox(int sig) {
  ::unlink(g_mailbox);
  std::signal(sig, SIG_DFL);
  std::raise(sig);
}

class Realtime : public Split<RealtimeLink> {
 public:
  ~Realtime() override { if (created_) ::unlink(g_mailbox); }
  bool open(const char* path, std::string& err) {
    if (std::strlen(path) >= sizeof g_mailbox || !box_.create(path, true, err)) return false;
    created_ = true;
    std::strcpy(g_mailbox, path);
    std::signal(SIGINT, removeMailbox);
    std::signal(SIGTERM, removeMailbox);
    return true;
  }

  void tick() override {}  // 它有自己的時鐘
  bool connected() const override { return connected_; }
  bool wait(int timeout_ms) override { return box_.wait(timeout_ms); }

  Got answer(FpgaBus& bus) override {
    Got got = Got::Access;
    box_->n_commands = 0;
    if (box_->op == Mailbox::Hello) {
      telemetry_ = {};
      commands_.clear();
      connected_ = true;
      notices_.push_back("控制程式連線（行程 " + std::to_string(box_->val) + "）");
      got = Got::Connected;
    } else if (box_->op == Mailbox::Done) {
      takeReport();
      giveCommands();
      got = Got::TickDone;
    } else {
      access(bus);
    }
    box_->op = Mailbox::Answer;
    box_.handOver();
    return got;
  }

  void checkPeer() override {
    if (!connected_ || box_.peerAlive()) return;
    connected_ = false;
    commands_.clear();  // 沒送出去的命令不能留給下一個控制程式
    notices_.push_back("控制程式離線");
  }

 private:
  bool created_ = false, connected_ = false;
};
}  // namespace

bool findControlExe(std::string& exe, std::string& err) {
  if (exe.empty()) {
    char self[4096];
    const ssize_t n = ::readlink("/proc/self/exe", self, sizeof self);
    if (n > 0) exe.assign(self, static_cast<size_t>(n));
    exe = exe.substr(0, exe.rfind('/') + 1) + "platform3_ctl";
  }
  if (::access(exe.c_str(), X_OK) == 0) return true;
  err = "找不到控制行程的執行檔 " + exe;
  return false;
}
std::unique_ptr<ControlLink> startLockstep(FpgaBus& bus, const ControlParams& params, const std::string& exe) {
  return std::make_unique<Lockstep>(bus, params, exe);
}
std::unique_ptr<RealtimeLink> openRealtime(std::string& err, const char* path) {
  auto link = std::make_unique<Realtime>();
  if (!link->open(path ? path : kRealtimeMailbox, err)) return nullptr;
  return link;
}
bool useRealtimePriority() {
  sched_param sp{};
  sp.sched_priority = 70;
  return ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &sp) == 0;
}

#endif
