#include "mailbox.h"

#include <fcntl.h>
#include <linux/futex.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <new>

namespace {
using Clock = std::chrono::steady_clock;

void relax() {
#if defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#elif defined(__arm__) || defined(__aarch64__)
  __asm__ volatile("yield");
#endif
}

void futex(std::atomic<uint32_t>& word, int op, uint32_t val, int timeout_ms) {
  // SYS_futex 要的是核心的 timespec（兩個 long），32 位元 ARM 上不一定和 C 函式庫的一樣
  const struct { long sec, nsec; } t{timeout_ms / 1000, timeout_ms % 1000 * 1000000L};
  ::syscall(SYS_futex, reinterpret_cast<uint32_t*>(&word), op, val, op == FUTEX_WAIT ? &t : nullptr, nullptr, 0);
}

// 用檔案鎖表示「這一端有行程在」：第 0 個 byte 是模擬器，第 1 個是控制程式。
// 行程一結束，核心就會放掉鎖，所以不用管對方是怎麼死的，也不會有行程編號被重複使用的問題
struct flock byteLock(Mailbox::Side side) {
  struct flock f {};
  f.l_type = F_WRLCK;
  f.l_whence = SEEK_SET;
  f.l_start = side;
  f.l_len = 1;
  return f;
}
bool claim(int fd, Mailbox::Side side) {
  struct flock f = byteLock(side);
  return ::fcntl(fd, F_OFD_SETLK, &f) == 0;
}
bool claimed(int fd, Mailbox::Side side) {  // 有沒有「別人」占著
  struct flock f = byteLock(side);
  return ::fcntl(fd, F_OFD_GETLK, &f) == 0 && f.l_type != F_UNLCK;
}
}  // namespace

MailboxPort::~MailboxPort() {
  if (box_) ::munmap(box_, sizeof(Mailbox));
  if (fd_ >= 0) ::close(fd_);  // 鎖跟著放掉
}

bool MailboxPort::create(const char* path, bool realtime, std::string& err) {
  if (!path) {
    fd_ = ::memfd_create("platform3", MFD_CLOEXEC);
  } else {
    // 上次留下的檔案一律換成新的，還連著舊檔的控制程式會知道舊的模擬器已經不在
    const int old = ::open(path, O_RDWR | O_CLOEXEC);
    if (old >= 0) {
      const bool busy = claimed(old, Mailbox::Sim);
      ::close(old);
      if (busy) { err = "已經有一個 platform3_sim serve 在執行"; return false; }
    }
    ::unlink(path);
    fd_ = ::open(path, O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
  }
  void* p = MAP_FAILED;
  if (fd_ >= 0 && ::ftruncate(fd_, sizeof(Mailbox)) == 0)
    p = ::mmap(nullptr, sizeof(Mailbox), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (p == MAP_FAILED) {
    err = "無法建立共享記憶體：";
    if (path && errno == EEXIST) err += std::string(path) + " 是別的使用者留下的，要先刪掉";
    else                         err += std::strerror(errno);
    return false;
  }
  box_ = new (p) Mailbox;
  box_->realtime = realtime;
  box_->turn = realtime ? Mailbox::Ctl : Mailbox::Sim;  // 先開口的那一邊
  if (!claim(fd_, Mailbox::Sim)) {  // 內容都準備好了才占位，對方看到占位才會用
    err = std::string("無法鎖住共享記憶體：") + std::strerror(errno);
    return false;
  }
  return true;
}

bool MailboxPort::attach(const char* path, std::string& err) {
  fd_ = ::open(path, O_RDWR | O_CLOEXEC);
  if (fd_ < 0 && errno == EACCES) {
    err = "沒有權限連到模擬器，要用同一個使用者執行，或加 sudo";
    return false;
  }
  if (fd_ < 0 || !claimed(fd_, Mailbox::Sim)) {
    err = "找不到模擬器，先在另一個終端機執行 platform3_sim serve";
    return false;
  }
  struct stat st {};
  const char* const mismatch = "控制程式和模擬器是不同版本編出來的，兩邊都要重新編譯";
  if (::fstat(fd_, &st) != 0 || st.st_size != static_cast<off_t>(sizeof(Mailbox))) { err = mismatch; return false; }
  void* p = ::mmap(nullptr, sizeof(Mailbox), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (p == MAP_FAILED) { err = std::string("無法映射共享記憶體：") + std::strerror(errno); return false; }
  box_ = static_cast<Mailbox*>(p);
  if (box_->magic != Mailbox::kMagic || box_->size != sizeof(Mailbox)) { err = mismatch; return false; }
  if (!claim(fd_, Mailbox::Ctl)) { err = "已經有另一個控制程式連著模擬器"; return false; }
  return true;
}

std::string MailboxPort::path() const {
  return "/proc/" + std::to_string(::getpid()) + "/fd/" + std::to_string(fd_);
}

void MailboxPort::handOver() {
  const uint32_t to = 1 - me_;
  box_->turn.store(to);
  if (box_->asleep[to].load()) futex(box_->turn, FUTEX_WAKE, 1, 0);
}

// 一次 tick() 要等大約四十次，每次對方通常幾微秒內就做完。一開始就睡的話，
// 光是叫醒就要幾十微秒，整體會慢幾十倍，所以先原地轉一小段時間，等不到才睡
bool MailboxPort::wait(int timeout_ms) {
  static const bool can_spin = [] {  // 只有一顆核心可用時，原地轉只會擋住對方
    cpu_set_t cpus;
    return ::sched_getaffinity(0, sizeof cpus, &cpus) != 0 || CPU_COUNT(&cpus) > 1;
  }();
  auto mine = [this] { return box_->turn.load() == me_; };
  if (mine()) return true;
  const auto start = Clock::now();
  while (can_spin && Clock::now() - start < std::chrono::microseconds(50))
    for (int i = 0; i < 32; ++i) {
      if (mine()) return true;
      relax();
    }
  do {
    // 先舉手再看一次：對方若在這之間交過來，不是它看到我睡了，就是我看到輪到自己了
    box_->asleep[me_].store(1);
    if (!mine()) futex(box_->turn, FUTEX_WAIT, 1 - me_, timeout_ms);
    box_->asleep[me_].store(0);
    if (mine()) return true;
  } while (Clock::now() - start < std::chrono::milliseconds(timeout_ms));
  return false;
}

bool MailboxPort::peerAlive() const {
  return claimed(fd_, me_ == Mailbox::Sim ? Mailbox::Ctl : Mailbox::Sim);
}
