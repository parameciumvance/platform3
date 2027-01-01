#include "web_ui.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

#include "scenario.h"
#include "split_control.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
using Socket = SOCKET;
static void closeSocket(Socket s) { closesocket(s); }
static constexpr int kSendFlags = 0;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using Socket = int;
static void closeSocket(Socket s) { ::close(s); }
static constexpr Socket INVALID_SOCKET = -1;
static constexpr int kSendFlags = MSG_NOSIGNAL;
#endif

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr double kDeg = 3.14159265358979323846 / 180;

std::string format(const char* f, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}
std::string quote(const std::string& s) {
  std::string o = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (static_cast<unsigned char>(c) < 0x20) o += ' ';
    else o += c;
  }
  return o + '"';
}

// 模擬在自己的執行緒上推進；網路執行緒透過 mutex 讀狀態、下命令
class App {
 public:
  App(const Config& cfg, std::string scenarios, std::unique_ptr<RealtimeLink> rt)
      : base_(cfg), dir_(std::move(scenarios)), rt_(std::move(rt)) { restart(nullptr); }

  void start() {
    if (rt_) {
      std::thread([this] { realtimeLoop(); }).detach();
      std::thread([this] { answerLoop(); }).detach();
    } else {
      std::thread([this] { loop(); }).detach();
    }
  }

  void loop() {
    auto last = Clock::now();
    double owed = 0;
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      const auto now = Clock::now();
      const double wall = std::chrono::duration<double>(now - last).count();
      last = now;
      std::lock_guard<std::mutex> lk(m_);
      if (paused_) { owed = 0; continue; }
      owed = std::min(owed + wall * speed_, 0.1);  // 電腦跟不上時就變慢，不補跑
      for (; owed >= 1e-3; owed -= 1e-3) step();
    }
  }

  // 真實時間模式：每 1 ms 走一步。電腦忙不過來而晚了，就讓模擬變慢，不補跑；
  // 補跑會在一瞬間吃掉好幾筆 FIFO，看起來像控制程式沒餵資料，其實不是它的錯
  void realtimeLoop() {
    if (!useRealtimePriority()) std::printf("沒有即時排程的權限，電腦忙的時候可能會誤報 UNDERRUN（加 sudo 就有）\n");
    std::fflush(stdout);
    auto next = Clock::now();
    for (;;) {
      next += std::chrono::milliseconds(1);
      std::this_thread::sleep_until(next);
      if (Clock::now() - next > std::chrono::milliseconds(2)) next = Clock::now();
      std::lock_guard<std::mutex> lk(m_);
      step();
    }
  }

  // 真實時間模式：控制程式隨時會來讀寫暫存器，和上面的推進交錯進行
  void answerLoop() {
    useRealtimePriority();
    for (;;) {
      const bool asked = rt_->wait(50);
      {
        std::lock_guard<std::mutex> lk(m_);
        if (asked && s_->world.armRunning()) {
          const auto got = rt_->answer(s_->bus());
          if (got == RealtimeLink::Got::TickDone) s_->tickDone();
          if (got == RealtimeLink::Got::Connected) s_->controlRestarted();
          continue;
        }
        rt_->checkPeer();
        // 卡住的那個已經被關掉，注入的「當掉」就跟著結束，不然下一個控制程式永遠連不上
        std::string err;
        if (asked && !rt_->connected()) s_->world.inject("arm_kill on=0", err);
      }
      // 注入了「控制程式卡住」：先不回答，它就會停在那次讀寫上
      if (asked) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  }

  std::string command(const std::string& line) {
    std::lock_guard<std::mutex> lk(m_);
    const auto sp = line.find(' ');
    const std::string verb = line.substr(0, sp), arg = sp == std::string::npos ? "" : line.substr(sp + 1);
    std::string err;
    if (verb == "do") {
      if (!s_->ctl.connected()) return "控制程式沒有連線";
      s_->note("命令：" + arg);
      return s_->ctl.post(arg.c_str()) ? "" : "命令太長或佇列滿了";
    }
    if (verb == "inject") {
      if (!s_->world.inject(arg, err)) return err;
      s_->note("注入：" + arg);
      return "";
    }
    if (rt_ && (verb == "speed" || verb == "pause" || verb == "play")) return "真實時間模式不能暫停、改速度或跑情境";
    if (verb == "speed") { speed_ = std::clamp(std::atof(arg.c_str()), 0.01, 10.0); return ""; }
    if (verb == "pause") { paused_ = true; return ""; }
    if (verb == "resume") { paused_ = false; return ""; }
    if (verb == "restart") { restart(nullptr); return ""; }
    if (verb == "play") {
      if (arg.find_first_of("/\\") != std::string::npos) return "檔名不對";
      Scenario sc;
      if (!sc.load((fs::path(dir_) / arg).string(), err)) return err;
      return restart(&sc);
    }
    return "不認得的命令";
  }

  std::string scenarioList() const {
    std::vector<std::string> names;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir_, ec))
      if (e.path().extension() == ".scn") names.push_back(e.path().filename().string());
    std::sort(names.begin(), names.end());
    std::string out = "[";
    for (const auto& n : names) {
      Scenario sc;
      std::string err;
      if (!sc.load((fs::path(dir_) / n).string(), err)) continue;
      out += (out.size() > 1 ? "," : "") + ("[" + quote(n) + "," + quote(sc.title) + "]");
    }
    return out + "]";
  }

  struct Cursor { int run = -1; size_t log = 0; uint64_t sample = 0; };
  std::string frame(Cursor& c) {
    std::lock_guard<std::mutex> lk(m_);
    if (c.run != run_) c = {run_, 0, 0};
    const World& w = s_->world;
    const Telemetry t = s_->ctl.telemetry();
    const World::Faults& f = w.faults();
    const Pose p = w.pose();
    // 開關狀態直接看 FPGA：控制程式沒連線時，它那份是舊的。FPGA 沒載入時一律當作沒觸發
    const uint32_t di = s_->bus().rd(regs::DI);
    const bool di_ok = s_->world.fpga().configured();
    std::string o = format("{\"run\":%d,\"t\":%.3f,\"realtime\":%d,\"link\":%d,\"speed\":%g,\"paused\":%d,\"state\":\"%s\",\"fault\":\"%s\",",
                           run_, w.time(), rt_ != nullptr, s_->ctl.connected(), speed_, paused_, name(t.state), name(t.fault));
    o += "\"faultText\":" + quote(text(t.fault));
    o += format(",\"faultAxis\":%d,\"homed\":%d,\"known\":%d,\"pose\":[%.3f,%.4f,%.4f],\"belief\":[%.3f,%.4f,%.4f],", t.fault_axis + 1,
                t.homed, s_->hasReference(), p.z, p.roll / kDeg, p.pitch / kDeg, t.pose.z, t.pose.roll / kDeg, t.pose.pitch / kDeg);
    o += format("\"out\":%d,\"relay\":%d,\"fifo\":%u,\"glitches\":%llu,\"ax\":[", w.outputsOn(), w.relayClosed(), t.fifo,
                static_cast<unsigned long long>(w.glitches()));
    for (int i = 0; i < 3; ++i) {
      o += format("%s{\"q\":%.4f,\"e\":%.4f,\"c\":%.4f,\"tq\":%.1f,\"ct\":%.0f,\"br\":%d,\"on\":%d,\"lp\":%d,\"ln\":%d,"
                  "\"hm\":%d,\"home\":%.1f,\"rej\":%u,\"rev\":%u,\"emi\":%d,\"alm\":", i ? "," : "",
                  s_->truePos(i), t.enc_mm[i], t.cmd_mm[i], w.torquePercent(i), w.contactN(i), w.brakeClosed(i),
                  w.torqueOn(i), di_ok && !(di & regs::di(i, regs::kDiLimPOk)), di_ok && !(di & regs::di(i, regs::kDiLimNOk)),
                  (di & regs::di(i, regs::kDiHome)) != 0, w.homeSensorMm(i), t.enc_rej[i], t.enc_rev[i], w.emiActive(i));
      o += (w.alarm(i) == DriveAlarm::None ? std::string("\"\"") : quote(::text(w.alarm(i)))) + "}";
    }
    o += format("],\"inj\":{\"estop\":%d,\"power24\":%d,\"arm\":%d,\"fpga\":%d,\"payload\":%g,\"ax\":[", f.estop,
                f.power24_off, f.arm_dead, f.fpga_off, f.payload_kg);
    for (int i = 0; i < 3; ++i)
      o += format("%s{\"limit\":%d,\"shift\":%g,\"dead\":%d,\"cut\":%d,\"jam\":%g,\"brake\":%g}", i ? "," : "",
                  f.limit_stuck[i][0] || f.limit_stuck[i][1], f.home_shift[i], f.home_dead[i], f.enc_cut[i], f.jam[i],
                  f.brake_ratio[i]);
    o += "]},\"play\":";
    if (player_) {
      static const char* const st[] = {"running", "passed", "failed"};
      o += "{\"title\":" + quote(play_title_) + ",\"status\":\"" + st[status_] + "\",\"why\":" + quote(player_->why()) + "}";
    } else {
      o += "null";
    }
    o += ",\"log\":[";
    for (bool first = true; c.log < s_->log().size(); ++c.log, first = false)
      o += format("%s[%.3f,", first ? "" : ",", s_->log()[c.log].t) + quote(s_->log()[c.log].text) + "]";
    o += "],\"s\":[";
    // 樣本只留最後 kKeep 筆；落後太多的連線從最舊的開始
    const uint64_t oldest = total_ > samples_.size() ? total_ - samples_.size() : 0;
    c.sample = std::max(c.sample, oldest);
    for (bool first = true; c.sample < total_; ++c.sample, first = false)
      o += (first ? "" : ",") + samples_[c.sample % kKeep];
    return o + "]}";
  }

  std::string geometry() const {
    const SimParams& p = base_.sim;
    const ControlParams& k = base_.control;
    return format("{\"x\":[%g,%g,%g],\"y\":[%g,%g,%g],\"stroke\":%g,\"limN\":%g,\"limP\":%g,\"softMin\":%g,\"softMax\":%g,"
                  "\"tiltMax\":%g,\"vMax\":%g,\"aMax\":%g}",
                  p.x1_mm, p.x2_mm, p.x3_mm, p.y1_mm, p.y2_mm, p.y3_mm, p.stroke_mm, p.limit_n_mm, p.limit_p_mm,
                  k.soft_min_mm, k.soft_max_mm, k.tilt_max_deg, k.v_max, k.a_max);
  }

 private:
  static constexpr size_t kKeep = 2000;

  void step() {
    if (player_ && status_ == ScenarioPlayer::Running) status_ = player_->poll();
    s_->stepMs();
    if (s_->world.time() >= next_sample_) sample();
  }

  std::string restart(const Scenario* sc) {
    Config cfg = base_;
    std::string err;
    if (sc)
      for (const auto& [k, v] : sc->sets)
        if (!cfg.set(k, v, err)) return err;
    if (err = checkParams(cfg.control); !err.empty()) return err;
    player_.reset();
    s_ = std::make_unique<Session>(cfg, rt_.get());
    status_ = ScenarioPlayer::Running;
    if (sc) {
      player_ = std::make_unique<ScenarioPlayer>(*sc, *s_);
      play_title_ = sc->title;
      s_->note("開始情境：" + sc->title);
    } else {
      s_->note("模擬開始，等 FPGA 載入");
    }
    paused_ = false;
    total_ = 0;
    samples_.clear();
    next_sample_ = 0;
    ++run_;
    return "";
  }

  void sample() {
    const Telemetry t = s_->ctl.telemetry();
    const World& w = s_->world;
    std::string o = format("[%.3f", w.time());
    for (int i = 0; i < 3; ++i) o += format(",%.3f", s_->truePos(i));
    for (int i = 0; i < 3; ++i) o += t.homed ? format(",%.4f", s_->truePos(i) - t.enc_mm[i]) : std::string(",null");
    for (int i = 0; i < 3; ++i) o += format(",%.4f", t.cmd_mm[i] - t.enc_mm[i]);
    for (int i = 0; i < 3; ++i) o += format(",%.1f", w.torquePercent(i));
    o += "]";
    if (samples_.size() < kKeep) samples_.push_back(std::move(o));
    else samples_[total_ % kKeep] = std::move(o);
    ++total_;
    next_sample_ = w.time() + std::max(1e-3, 10e-3 * std::min(speed_, 1.0)) - 1e-6;  // 慢動作時取樣更密
  }

  std::mutex m_;
  Config base_;
  std::string dir_, play_title_;
  std::unique_ptr<RealtimeLink> rt_;  // 有值就是真實時間模式
  std::unique_ptr<Session> s_;
  std::unique_ptr<ScenarioPlayer> player_;
  ScenarioPlayer::Status status_ = ScenarioPlayer::Running;
  std::vector<std::string> samples_;
  uint64_t total_ = 0;
  double speed_ = 1, next_sample_ = 0;
  bool paused_ = false;
  int run_ = 0;
};

bool sendAll(Socket s, const std::string& d) {
  for (size_t at = 0; at < d.size();) {
    const auto n = ::send(s, d.data() + at, static_cast<int>(d.size() - at), kSendFlags);
    if (n <= 0) return false;
    at += static_cast<size_t>(n);
  }
  return true;
}
void respond(Socket s, const char* status, const char* type, const std::string& body) {
  sendAll(s, format("HTTP/1.1 %s\r\nContent-Type: %s; charset=utf-8\r\nContent-Length: %zu\r\n"
                    "Cache-Control: no-store\r\nConnection: close\r\n\r\n", status, type, body.size()) + body);
}

void serve(Socket s, App& app, const std::string& page) {
  std::string req;
  char buf[4096];
  size_t head;
  while ((head = req.find("\r\n\r\n")) == std::string::npos && req.size() < 16384) {
    const auto n = ::recv(s, buf, sizeof buf, 0);
    if (n <= 0) { closeSocket(s); return; }
    req.append(buf, static_cast<size_t>(n));
  }
  auto header = [&](const std::string& key) {
    std::istringstream in(req.substr(0, head));
    for (std::string line; std::getline(in, line);) {
      const auto c = line.find(':');
      if (c != key.size()) continue;
      bool same = true;
      for (size_t i = 0; i < c; ++i) same = same && std::tolower(static_cast<unsigned char>(line[i])) == key[i];
      if (same) return line.substr(line.find_first_not_of(' ', c + 1), line.find_last_not_of("\r ") - line.find_first_not_of(' ', c + 1) + 1);
    }
    return std::string();
  };
  std::istringstream first(req);
  std::string method, path;
  first >> method >> path;

  if (method == "GET" && path == "/") {
    std::ifstream in(page, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    if (!in) respond(s, "404 Not Found", "text/plain", "找不到 " + page);
    else     respond(s, "200 OK", "text/html", ss.str());
  } else if (method == "GET" && path == "/setup") {
    respond(s, "200 OK", "application/json", "{\"geo\":" + app.geometry() + ",\"scenarios\":" + app.scenarioList() + "}");
  } else if (method == "GET" && path == "/events") {
    if (sendAll(s, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")) {
      App::Cursor c;
      while (sendAll(s, "data: " + app.frame(c) + "\n\n")) std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
  } else if (method == "POST" && path == "/cmd") {
    // 只接受這個頁面自己送來的命令，擋掉其他網站
    const std::string origin = header("origin");
    const size_t len = static_cast<size_t>(std::max(0, std::atoi(header("content-length").c_str())));
    std::string body = req.substr(head + 4);
    while (body.size() < len && len < 4096) {
      const auto n = ::recv(s, buf, sizeof buf, 0);
      if (n <= 0) break;
      body.append(buf, static_cast<size_t>(n));
    }
    if (!origin.empty() && origin != "http://" + header("host")) {
      respond(s, "403 Forbidden", "text/plain", "來源不對");
    } else {
      const std::string err = app.command(body);
      respond(s, err.empty() ? "200 OK" : "400 Bad Request", "text/plain", err);
    }
  } else {
    respond(s, "404 Not Found", "text/plain", "沒有這個頁面");
  }
  closeSocket(s);
}
}  // namespace

int runWebUi(const Config& cfg, int port, const std::string& project_dir, bool realtime) {
#ifdef _WIN32
  WSADATA wsa;
  WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
  const Socket ls = ::socket(AF_INET, SOCK_STREAM, 0);
  const int yes = 1;
  ::setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof yes);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(port));
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // 只開給本機
  if (ls == INVALID_SOCKET || ::bind(ls, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || ::listen(ls, 8) != 0) {
    std::fprintf(stderr, "連接埠 %d 打不開，可能已經被占用，試試 --port 8081\n", port);
    return 2;
  }
  std::unique_ptr<RealtimeLink> rt;
  std::string err;
  if (realtime && !(rt = openRealtime(err))) { std::fprintf(stderr, "%s\n", err.c_str()); return 2; }
  static App app(cfg, project_dir + "/scenarios", std::move(rt));
  app.start();
  const std::string page = project_dir + "/sim/ui/index.html";
  std::printf("用瀏覽器開 http://127.0.0.1:%d ，按 Ctrl+C 結束\n", port);
  if (realtime) std::printf("控制程式要另外啟動，例如在另一個終端機執行：\n  ./build/platform3_arm --sim config/platform.ini\n");
  std::fflush(stdout);
  for (;;) {
    const Socket s = ::accept(ls, nullptr, nullptr);
    if (s == INVALID_SOCKET) continue;
    std::thread([s, page] { serve(s, app, page); }).detach();
  }
}
