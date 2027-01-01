// 單元測試：控制程式的數學、訊號層級的模型、動力學和解析解的比對。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "../control/controller.h"
#include "../sim/scenario.h"
#include "../sim/split_control.h"
#ifdef __linux__
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <fstream>
#include <mutex>
#include <thread>

#include "../link/sim_link.h"
#endif

static int g_checks = 0, g_failed = 0;
#define CHECK(cond) do { ++g_checks; if (!(cond)) { ++g_failed; std::printf("  失敗 %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define NEAR(a, b, tol) do { ++g_checks; const double x_ = (a), y_ = (b); if (!(std::fabs(x_ - y_) <= (tol))) { ++g_failed; \
  std::printf("  失敗 %s:%d  %s = %.6g，應為 %.6g ± %.2g\n", __FILE__, __LINE__, #a, x_, y_, static_cast<double>(tol)); } } while (0)

// 計算 tick() 期間的動態配置次數
static bool g_counting = false;
static long g_allocs = 0;
void* operator new(std::size_t n) {
  if (g_counting) ++g_allocs;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

static void scurveLimits() {
  Rng r(7);
  for (int k = 0; k < 200; ++k) {
    const double v = r.logUniform(0.1, 20), a = r.logUniform(0.5, 100), j = r.logUniform(5, 2000);
    SCurve c;
    c.plan(v, a, j);
    const double T = c.duration(), h = T / 20000;
    double vm = 0, am = 0, jm = 0, prev = 0;
    bool mono = true;
    for (int i = 3; i <= 20000; ++i) {
      const double s0 = c.at((i - 3) * h), s1 = c.at((i - 2) * h), s2 = c.at((i - 1) * h), s3 = c.at(i * h);
      vm = std::max(vm, (s3 - s2) / h);
      am = std::max(am, std::fabs(s3 - 2 * s2 + s1) / (h * h));
      jm = std::max(jm, std::fabs(s3 - 3 * s2 + 3 * s1 - s0) / (h * h * h));
      mono = mono && s3 >= prev - 1e-12;
      prev = s3;
    }
    CHECK(mono);
    CHECK(vm <= v * 1.0001);
    CHECK(am <= a * 1.001);
    CHECK(jm <= j * 1.05 + 1e-13 / (h * h * h));  // 第二項是數值差分的捨入誤差
    NEAR(c.at(0), 0, 1e-12);
    NEAR(c.at(T), 1, 1e-12);
    NEAR(c.at(T / 2), 0.5, 1e-9);
  }
}

static void kinematicsRoundTrip() {
  const double x[3] = {0, -433, 433}, y[3] = {500, -250, -250};
  Kinematics k;
  CHECK(k.init(x, y));
  Rng r(3);
  for (int n = 0; n < 1000; ++n) {
    const Pose p{r.uniform(20, 280), r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3)};
    double q[3];
    k.inverse(p, q);
    const Pose b = k.forward(q);
    NEAR(b.z, p.z, 1e-9);
    NEAR(b.roll, p.roll, 1e-12);
    NEAR(b.pitch, p.pitch, 1e-12);
  }
  const double line_x[3] = {0, 100, 200}, line_y[3] = {0, 100, 200};
  CHECK(!k.init(line_x, line_y));
}

// 沒有雜訊時，逐時脈模擬和直接算術的結果要一樣。
// 用 1 個時脈寬的毛刺（一定會被濾掉）強迫走逐時脈那條路。
static void decoderFastSlowAgree() {
  Rng r(11);
  QuadInput fast, slow;
  PulseInput pf, ps;
  int64_t nf = 0, ns = 0, p = 0;
  double c = 123.4;
  constexpr int ck = FpgaModel::kClocksPerStep;
  for (int n = 0; n < 40000; ++n) {
    const double v = 24 * std::sin(n * 0.0007) + r.uniform(-0.5, 0.5);
    GlitchList none, tiny, tiny_p;
    for (int k = r.poisson(1.5); k > 0; --k) {
      const uint32_t line = r.next();
      const int at = static_cast<int>(r.uniform() * ck);
      tiny.add(static_cast<uint8_t>(line % 3), at, 1, ck);
      tiny_p.add(static_cast<uint8_t>(line % 2), at, 1, ck);
    }
    tiny.sort();
    tiny_p.sort();
    fast.step(c, c + v, ck, none, 20, 100, 1000);
    slow.step(c, c + v, ck, tiny, 20, 100, 1000);
    const auto d = static_cast<int64_t>(v * 4294967296.0);
    nf += pf.step(p, p + d, ck, 80, none, 10);
    ns += ps.step(p, p + d, ck, 80, tiny_p, 10);
    c += v;
    p += d;
  }
  CHECK(fast.count == slow.count);
  CHECK(fast.z_count == slow.z_count && fast.z_count > 100);
  CHECK(std::abs(fast.z_latch - slow.z_latch) <= 1);
  CHECK(slow.illegal == 0);
  CHECK(fast.reversals == slow.reversals);
  CHECK(slow.rejected > 1000);
  CHECK(nf == ns);
  CHECK(nf == (p >> 32));
}

static void glitchEffects() {
  constexpr int ck = FpgaModel::kClocksPerStep;
  // A 相毛刺蓋過 B 相的邊緣：無聲地差 4 格，沒有任何不合法跳變
  QuadInput q;
  GlitchList g;
  g.add(QuadInput::A, 3550, 400, ck);  // 位置 0.5 → 2.5，在第 3750 個時脈從第 1 格進入第 2 格（B 上升）
  q.step(0.5, 2.5, ck, g, 20, 100, 1000);
  CHECK(q.count == 2 - 4);
  CHECK(q.illegal == 0);
  CHECK(q.reversals >= 1);
  // 同一個毛刺，濾波設得比它長就沒事
  QuadInput q2;
  q2.step(0.5, 2.5, ck, g, 450, 450, 1000);
  CHECK(q2.count == 2);
  // 每條線的電位維持兩格（這裡是 400 個時脈）。濾波比它長，沒有雜訊也會漏數
  QuadInput q3;
  for (int n = 0; n < 100; ++n) q3.step(n * 25, (n + 1) * 25, ck, GlitchList{}, 450, 450, 1000);
  CHECK(q3.count < 2400);
  QuadInput q4;
  for (int n = 0; n < 100; ++n) q4.step(n * 25, (n + 1) * 25, ck, GlitchList{}, 300, 300, 1000);
  CHECK(q4.count == 2500);
  // 脈波線毛刺：低電位時多一個脈波；方向線毛刺蓋住一個真脈波時，往回數
  const int64_t one = 1ll << 32;
  PulseInput p;
  GlitchList h;
  h.add(PulseInput::Pul, 1000, 30, ck);
  CHECK(p.step(one / 4, one / 2, ck, 80, h, 10) == 1);
  PulseInput p2;
  GlitchList d;
  d.add(PulseInput::Dir, 2400, 200, ck);
  CHECK(p2.step(one / 2, one / 2 + one, ck, 80, d, 10) == -1);
}

static void plantAgainstAnalytic() {
  SimParams sp;
  sp.coulomb_n = sp.viscous = 0;
  const double r = sp.rotor_kgcm2 * 1e-4 * std::pow(2 * 3.14159265358979 / 0.01, 2);
  // 自由下墜：螺桿會被反推，轉子慣量讓加速度小於 g
  Plant p;
  p.configure(sp);
  for (double& q : p.q) q = 0.2;
  const double zero[3] = {0, 0, 0};
  for (int n = 0; n < 2000; ++n) p.step(50e-6, zero, zero);
  const double a = sp.mass_kg * 9.80665 / (sp.mass_kg + 3 * r);
  for (int i = 0; i < 3; ++i) NEAR((0.2 - p.q[i]) * 1e3, 0.5 * a * 0.01 * 1e3, 0.05);
  // 偏心負載的靜力分配：w_i = 1/3 + 2/3 * (x*xi + y*yi) / R^2
  Plant s;
  s.configure(sp);
  s.setPayload(60, 300, 100);
  for (double& q : s.q) q = 0.15;
  const double x[3] = {0, -0.433, 0.433}, y[3] = {0.5, -0.25, -0.25};
  double hold[3];
  for (int i = 0; i < 3; ++i)
    hold[i] = 9.80665 * (sp.mass_kg / 3 + 60 * (1.0 / 3 + 2.0 / 3 * (0.3 * x[i] + 0.1 * y[i]) / 0.25));
  for (int n = 0; n < 2000; ++n) s.step(50e-6, hold, zero);
  for (int i = 0; i < 3; ++i) NEAR(s.q[i] * 1e3, 150, 0.02);
  // 煞車夠力就完全不動，不夠力就往下滑
  const double brake[3] = {1500, 1500, 1500}, weak[3] = {300, 300, 300};
  Plant b;
  b.configure(sp);
  for (double& q : b.q) q = 0.15;
  for (int n = 0; n < 20000; ++n) b.step(50e-6, zero, brake);
  for (int i = 0; i < 3; ++i) NEAR(b.q[i] * 1e3, 150, 1e-6);
  for (int n = 0; n < 4000; ++n) b.step(50e-6, zero, weak);
  CHECK(b.q[0] < 0.12);
  // 掉到硬擋塊會停住，不會穿過去
  for (int n = 0; n < 40000; ++n) b.step(50e-6, zero, weak);
  for (int i = 0; i < 3; ++i) { CHECK(b.q[i] > -0.0005 && b.q[i] < 0.0005); NEAR(b.v[i], 0, 1e-6); }
}

static void fpgaStopsTogether() {
  FpgaModel f;
  f.setConfigured(true);
  f.wr(regs::STOP_MS, 60);
  for (int i = 0; i < 3; ++i) f.wr(regs::axis(i, regs::FE_LIMIT), 1u << 30);
  f.wr(regs::CTRL, regs::kCtrlOutEn);
  const uint32_t ok = 0x0B0B0B | regs::kDiEstopOk | regs::kDiSafetyOk;
  const double z[3] = {0, 0, 0};
  const bool en[3] = {true, true, true};
  const GlitchList none[3] = {};
  int beat = 0;
  auto ms = [&](int n) {
    for (int k = 0; k < n; ++k) {
      f.wr(regs::HEARTBEAT, static_cast<uint32_t>(++beat));
      for (int j = 0; j < FpgaModel::kStepsPerMs; ++j) { f.begin(); f.end(z, z, en, none, ok, 10000); }
    }
  };
  auto cmd = [&](int i) { f.wr(regs::SNAP, 1); return static_cast<int32_t>(f.rd(regs::axis(i, regs::CMD))); };
  ms(5);
  const int v[3] = {200, -100, 50};  // 每 ms 幾個脈波
  int pos[3] = {0, 0, 0};
  auto push = [&](const int (&p)[3]) {
    for (int i = 0; i < 3; ++i) { f.wr(regs::axis(i, regs::TGT_INT), static_cast<uint32_t>(p[i])); f.wr(regs::axis(i, regs::TGT_FRAC), 0); }
    f.wr(regs::FIFO_PUSH, 1);
  };
  for (int k = 0; k < 14; ++k) {
    for (int i = 0; i < 3; ++i) pos[i] += v[i];
    push(pos);
  }
  f.wr(regs::CTRL, regs::kCtrlOutEn | regs::kCtrlRun);
  ms(14);
  for (int i = 0; i < 3; ++i) CHECK(cmd(i) == pos[i]);
  ms(30);  // FIFO 空了，減速到一半
  CHECK((f.rd(regs::STATUS) & 7) == regs::kStopping);
  CHECK(f.rd(regs::FAULT_FIRST) == regs::kFaultUnderrun);
  push(pos);  // ARM 這時才推完上個週期剩下的目標
  ms(35);
  CHECK((f.rd(regs::STATUS) & 7) == regs::kHalted);
  for (int i = 0; i < 3; ++i) NEAR(cmd(i) - pos[i], v[i] * 60 / 2.0, 1);  // 每軸剛好走 v*T/2

  // 晚到的目標不能留著，否則下次啟動第一件事就是跳回舊位置
  CHECK(f.rd(regs::FIFO_LEVEL) == 0);
  f.wr(regs::CTRL, regs::kCtrlOutEn);
  f.wr(regs::FAULT, 0xFFFFFFFF);
  ms(2);
  push(pos);  // 上一個控制程式在 IDLE 時留下的
  const int here[3] = {5000, 6000, 7000};
  for (int i = 0; i < 3; ++i) f.wr(regs::axis(i, regs::PRELOAD), static_cast<uint32_t>(here[i]));
  push(here);
  f.wr(regs::CTRL, regs::kCtrlOutEn | regs::kCtrlRun);
  ms(1);
  CHECK((f.rd(regs::STATUS) & 7) == regs::kRun);
  for (int i = 0; i < 3; ++i) CHECK(cmd(i) == here[i]);
}

// 板子上的 tick() 不是一瞬間做完的，中途 FPGA 照樣往前走。這裡讓它在第 k 次讀寫暫存器時
// 被耽擱 12 ms，FIFO 因此空掉、FPGA 停機，再換一個控制程式接手，看第一步會不會跳。
// k 從頭掃到尾，每個時間點都試過
static void delayedInsideTick() {
  struct SlowBus : FpgaBus {
    explicit SlowBus(World& world) : w(world) {}
    uint32_t rd(uint32_t off) override { pause(); return w.fpga().rd(off); }
    void     wr(uint32_t off, uint32_t v) override { pause(); w.fpga().wr(off, v); }
    void     pause() { if (left > 0 && --left == 0) for (int i = 0; i < 12 * FpgaModel::kStepsPerMs; ++i) w.step(); }
    World& w;
    int left = 0;
  };
  for (int k = 1; k <= 50; ++k) {
    const Config c;
    World w(c.sim);
    SlowBus bus(w);
    auto run = [&](Controller& ctl, int ms) {
      for (; ms > 0; --ms) {
        for (int i = 0; i < FpgaModel::kStepsPerMs; ++i) w.step();
        ctl.tick();
      }
    };
    Controller first(bus, c.control);
    run(first, 400); first.post("enable");
    run(first, 300); first.post("home");
    run(first, 300);
    CHECK(first.telemetry().state == State::Homing);
    bus.left = k;
    run(first, 200);
    CHECK(first.telemetry().fault == Fault::Underrun);

    Controller second(bus, c.control);
    run(second, 50); second.post("enable");
    const double was = w.positionMm(0);
    double worst = 0;
    for (int ms = 0; ms < 400; ++ms) { run(second, 1); worst = std::max(worst, std::fabs(w.positionMm(0) - was)); }
    CHECK(second.telemetry().state == State::Idle);
    CHECK(worst < 0.2);  // 煞車放開、伺服接手時本來就會沉一點
  }
}

static void tickNeverAllocates() {
  Config c;
  World w(c.sim);
  Controller ctl(w.fpga(), c.control);
  double worst = 0, sum = 0;
  long n = 0;
  w.setArm([&] {
    const auto a = std::chrono::steady_clock::now();
    g_counting = true;
    ctl.tick();
    g_counting = false;
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - a).count();
    worst = std::max(worst, us); sum += us; ++n;
  });
  const char* const script[] = {"enable", "home", "move 150 0 0", "wave roll 4 0.5 4", "stop", "disable"};
  const double at[] = {0.5, 1, 8, 10, 13, 15};
  size_t k = 0;
  while (w.time() < 17) {
    if (k < 6 && w.time() >= at[k]) ctl.post(script[k++]);
    w.step();
  }
  CHECK(k == 6);
  CHECK(ctl.telemetry().state == State::Disabled && ctl.telemetry().homed);
  CHECK(g_allocs == 0);
  std::printf("  tick() 共 %ld 次，動態配置 %ld 次，這台 PC 上平均 %.2f µs（含暫存器模擬）\n", n, g_allocs, sum / static_cast<double>(n));
}

static void sameSeedSameResult() {
  auto run = [](int seed) {
    Config c;
    c.sim.seed = seed;
    Session s(c);
    std::string err;
    for (int i = 0; i < 400; ++i) s.stepMs();
    s.ctl.post("enable");
    for (int i = 0; i < 300; ++i) s.stepMs();
    s.ctl.post("home");
    s.world.inject("emi axis=all lines=enc,di rate=500 width=100-800 dur=5", err);
    for (int i = 0; i < 3000; ++i) s.stepMs();
    const Telemetry t = s.ctl.telemetry();
    return t.enc_mm[0] * 1e6 + t.enc_rej[1] * 1e3 + t.enc_rev[2];
  };
  const double a = run(1), b = run(1), c = run(2);
  CHECK(a == b);
  CHECK(a != c);
}

static void badInputsAreReported() {
  Config c;
  std::string err;
  CHECK(!c.set("control.v_maxx", "1", err));
  CHECK(!c.set("sim.mass_kg", "abc", err));
  CHECK(c.set("control.v_max", "120", err) && c.control.v_max == 120);
  CHECK(checkParams(c.control).empty());
  ControlParams bad = c.control;
  bad.enc_filter_ck = 5000;
  CHECK(!checkParams(bad).empty());
  bad = c.control;
  bad.x3_mm = bad.x2_mm; bad.y3_mm = bad.y2_mm;
  CHECK(!checkParams(bad).empty());
  Config file;
  CHECK(file.load(PROJECT_DIR "/config/platform.ini", err));
  CHECK(file.sim.x2_mm == file.control.x2_mm && file.sim.lead_mm == file.control.lead_mm);
  CHECK(!file.load("no_such_file.ini", err));
  World w(c.sim);
  CHECK(!w.inject("emi axes=1", err));
  CHECK(!w.inject("jam axis=9 n=1", err));
  CHECK(!w.inject("explode", err));
  CHECK(w.inject("jam axis=2 n=500", err));
}

#ifdef __linux__
// 控制程式在同一個行程，或在另一個行程鎖步執行，事件記錄和最後的位置要完全相同
static void splitGivesSameResult() {
  Config one, two;
  std::string err;
  CHECK(one.load(PROJECT_DIR "/config/platform.ini", err));
  two = one;
  CHECK(findControlExe(two.ctl_exe, err));
  auto play = [&](Config c, const char* file) {
    Scenario sc;
    CHECK(sc.load(std::string(PROJECT_DIR "/scenarios/") + file, err));
    for (const auto& [k, v] : sc.sets) CHECK(c.set(k, v, err));
    Session s(c);
    ScenarioPlayer p(sc, s);
    while (p.poll() == ScenarioPlayer::Running) s.stepMs();
    std::string out;
    char buf[64];
    for (const auto& l : s.log()) { std::snprintf(buf, sizeof buf, "%.6f ", l.t); out += buf + l.text + "\n"; }
    for (int i = 0; i < 3; ++i) { std::snprintf(buf, sizeof buf, "%.17g\n", s.world.positionMm(i)); out += buf; }
    return out;
  };
  // 包含改參數、干擾、控制程式卡住、FPGA 掉設定
  for (const char* f : {"01_normal.scn", "06_encoder_noise_wide.scn", "13_arm_stall_long.scn", "17_fpga_lost.scn"}) {
    const std::string a = play(one, f);
    CHECK(a.size() > 200 && a == play(two, f));
  }
}

// 鎖步時控制行程中途死掉：模擬不能跟著卡住，FPGA 要自己停住三軸、夾住煞車
static void controlProcessDies() {
  Config c;
  std::string exe, err;
  CHECK(findControlExe(exe, err));
  const std::string script = "/tmp/platform3-test-" + std::to_string(::getpid()) + ".sh";
  std::ofstream(script) << "#!/bin/sh\nexec timeout -s KILL 0.05 " << exe << " \"$1\"\n";
  ::chmod(script.c_str(), 0700);
  c.ctl_exe = script;
  Session s(c);
  for (int ms = 0; ms < 400; ++ms) s.stepMs();
  s.ctl.post("enable");
  for (int ms = 0; ms < 300; ++ms) s.stepMs();
  s.ctl.post("home");
  for (int ms = 0; ms < 600000 && s.ctl.connected(); ++ms) s.stepMs();
  for (int ms = 0; ms < 1000; ++ms) s.stepMs();
  CHECK(!s.ctl.connected());
  CHECK(!s.ctl.post("stop"));
  for (int i = 0; i < 3; ++i) CHECK(s.world.brakeClosed(i) && std::fabs(s.world.velocity(i)) < 1e-3);
  bool noted = false;
  for (const auto& l : s.log()) noted = noted || l.text.find("控制行程意外結束") == 0;
  CHECK(noted);
  ::unlink(script.c_str());

  c.ctl_exe = "/no/such/file";
  Session none(c);
  for (int ms = 0; ms < 10; ++ms) none.stepMs();
  CHECK(!none.ctl.connected());
}

// 真實時間模式：控制程式在任意時刻被強制結束，下一個都要能接上，而且讀到的值不能錯位
static void realtimeReconnects() {
  const std::string path = "/dev/shm/platform3-test-" + std::to_string(::getpid());
  std::string err;
  auto rt = openRealtime(err, path.c_str());
  CHECK(rt != nullptr);
  if (!rt) { std::printf("  %s\n", err.c_str()); return; }
  CHECK(openRealtime(err, path.c_str()) == nullptr);  // 同一個位置不能開兩個

  FpgaModel fpga;
  fpga.setConfigured(true);
  std::mutex m;
  std::atomic<bool> quit{false};
  std::atomic<int>  connected{0}, ticks{0};
  std::thread server([&] {
    while (!quit) {
      const bool asked = rt->wait(2);
      std::lock_guard<std::mutex> lk(m);
      if (!asked) { rt->checkPeer(); continue; }
      const auto got = rt->answer(fpga);
      connected += got == RealtimeLink::Got::Connected;
      ticks += got == RealtimeLink::Got::TickDone;
    }
  });
  const int kKills = 40;
  for (int k = 0; k < kKills; ++k) {
    const pid_t pid = ::fork();
    if (pid == 0) {
      SimLink sim;
      std::string e;
      if (!sim.open(path.c_str(), e)) ::_exit(3);
      static Controller ctl(sim, ControlParams{});
      for (uint32_t n = 1;; ++n) {  // 寫進去再讀回來，錯位一次就會對不上
        sim.wr(regs::DI_FILT_US, n);
        if (sim.rd(regs::ID) != regs::kId || sim.rd(regs::DI_FILT_US) != n) ::_exit(4);
        sim.beginTick(ctl);
        ctl.tick();
        sim.endTick(ctl);
      }
    }
    for (int i = 0; i < 5000 && connected <= k; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::this_thread::sleep_for(std::chrono::microseconds(137 * k));
    if (k == 0) {  // 已經有一個連著，第二個要被拒絕
      SimLink second;
      CHECK(!second.open(path.c_str(), err));
    }
    ::kill(pid, SIGKILL);
    int st = 0;
    ::waitpid(pid, &st, 0);
    CHECK(WIFSIGNALED(st) && WTERMSIG(st) == SIGKILL);  // 不是自己發現錯誤而結束的
  }
  for (int i = 0; i < 200; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    std::lock_guard<std::mutex> lk(m);
    if (!rt->connected()) break;
  }
  quit = true;
  server.join();
  CHECK(connected == kKills);
  CHECK(ticks > kKills);
  CHECK(!rt->connected());
  CHECK(!rt->post("enable"));
}
#endif

int main() {
  struct { const char* name; void (*fn)(); } tests[] = {
      {"S 曲線不超過速度、加速度、加加速度上限", scurveLimits},
      {"正逆運動學互為反函數", kinematicsRoundTrip},
      {"沒有雜訊時，逐時脈模擬等於直接計算", decoderFastSlowAgree},
      {"單一毛刺造成的計數錯誤符合推導", glitchEffects},
      {"下墜、偏心負載、煞車與擋塊符合解析解", plantAgainstAnalytic},
      {"FPGA 故障減速：三軸同時停，距離是 v*T/2，舊目標不會留到下次", fpgaStopsTogether},
      {"tick() 做到一半被耽擱，換控制程式接手後不會跳", delayedInsideTick},
      {"控制程式的 tick() 不配置記憶體", tickNeverAllocates},
      {"同一個亂數種子結果完全相同", sameSeedSameResult},
      {"打錯名稱會回報，不會默默忽略", badInputsAreReported},
#ifdef __linux__
      {"控制程式放到另一個行程，結果完全相同", splitGivesSameResult},
      {"控制行程死掉，模擬繼續走、三軸停住", controlProcessDies},
      {"控制程式隨時被強制結束，下一個都接得上", realtimeReconnects},
#endif
  };
  for (const auto& t : tests) {
    const int before = g_failed;
    t.fn();
    std::printf("%s  %s\n", g_failed == before ? "通過" : "失敗", t.name);
  }
  std::printf("\n%d 項檢查，%d 項失敗\n", g_checks, g_failed);
  return g_failed ? 1 : 0;
}
