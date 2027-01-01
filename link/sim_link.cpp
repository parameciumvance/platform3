#include "sim_link.h"

#include <unistd.h>

#include <cstring>

bool SimLink::open(const char* path, std::string& err) {
  if (!box_.attach(path, err)) return false;
  if (box_->realtime) ask(Mailbox::Hello, 0, static_cast<uint32_t>(::getpid()));
  return true;
}

// 等到輪到自己。模擬器停在中斷點或暫停時會一直等，它的行程不在了才放棄
bool SimLink::mine() {
  while (!gone_ && !box_.wait(100))
    if (!box_.peerAlive()) gone_ = true;
  return !gone_;
}

uint32_t SimLink::ask(uint32_t op, uint32_t off, uint32_t val) {
  if (!mine()) return 0;  // 剛連上時，上一個控制程式沒等完的那次讀寫可能還沒做完
  box_->op = op;
  box_->off = off;
  box_->val = val;
  box_.handOver();
  return mine() ? box_->val : 0;
}

bool SimLink::beginTick(Controller& ctl) {
  if (!mine() || box_->op == Mailbox::Exit) return false;
  for (uint32_t i = 0; i < box_->n_commands; ++i) ctl.post(box_->command[i]);
  box_->n_commands = 0;
  Line l;
  while (typed_.pop(l)) ctl.post(l.s);
  return true;
}

void SimLink::endTick(Controller& ctl) {
  Event e;
  if (!mine()) {
    while (ctl.poll(e)) shown_.push(e);
    return;
  }
  box_->telemetry = ctl.telemetry();
  box_->n_events = 0;
  while (box_->n_events < Mailbox::kMaxEvents && ctl.poll(e)) {
    box_->event[box_->n_events++] = e;
    shown_.push(e);
  }
  box_->op = Mailbox::Done;
  box_.handOver();
}

bool SimLink::post(const char* command) {
  Line l{};
  if (std::strlen(command) >= sizeof l.s) return false;
  std::strcpy(l.s, command);
  return typed_.push(l);
}
