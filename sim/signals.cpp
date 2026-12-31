#include "signals.h"

#include <algorithm>
#include <cmath>
#include <limits>

void GlitchList::add(uint8_t line, int start, int width, int step_ck) {
  if (n == kMax) return;
  width = std::clamp(width, 1, step_ck - 1);
  g[n++] = {std::min(start, step_ck - width), width, line};
}
void GlitchList::sort() {
  std::sort(g, g + n, [](const Glitch& a, const Glitch& b) { return a.start < b.start; });
}
bool GlitchList::active(uint8_t line, int k) const {
  bool on = false;
  for (int i = 0; i < n; ++i)
    if (g[i].line == line && k >= g[i].start && k < g[i].start + g[i].width) on = !on;
  return on;
}

namespace {
int64_t ifloor(double v) { return static_cast<int64_t>(std::floor(v)); }
int64_t mod(int64_t a, int64_t m) { const int64_t r = a % m; return r < 0 ? r + m : r; }

// 把排序好的毛刺合併成幾段 [k0, k1)，尾端多留濾波器反應的時間
template <class F>
void forWindows(const GlitchList& g, int n, int tail, F&& fn) {
  int k0 = -1, k1 = -1;
  for (int i = 0; i < g.n; ++i) {
    const int a = std::max(0, g.g[i].start - 2);
    const int b = std::min(n, g.g[i].start + g.g[i].width + tail);
    if (k0 < 0) { k0 = a; k1 = b; continue; }
    if (a <= k1) { k1 = std::max(k1, b); continue; }
    fn(k0, k1);
    k0 = a; k1 = b;
  }
  if (k0 >= 0) fn(k0, k1);
}
}  // namespace

// ---------------------------------------------------------------- 編碼器輸入

void QuadInput::clean(double c0, double c1, int cpr, bool z_ok) {
  const int64_t f0 = ifloor(c0), f1 = ifloor(c1);
  if (f1 != f0) {
    // 途中有沒有「進入」Z 相所在的那一格
    const int64_t m = f1 > f0 ? f1 - mod(f1, cpr) : f1 + mod(-f1, cpr);
    if (z_ok && (f1 > f0 ? m > f0 : m < f0)) {
      z_latch = static_cast<int32_t>(count + (m - f0));
      ++z_count;
    }
    count += static_cast<int32_t>(f1 - f0);
    turn(f1 > f0 ? 1 : -1);
  }
}

void QuadInput::window(double c0, double c1, int n, int k0, int k1, const GlitchList& g, int f, int fz_ck, int cpr) {
  // 一格四個狀態：00 → 10 → 11 → 01
  auto lines = [&](double c, bool& a, bool& b, bool& z) {
    const int64_t fl = ifloor(c);
    const int64_t s = mod(fl, 4);
    a = s == 1 || s == 2;
    b = s >= 2;
    z = mod(fl, cpr) == 0;
  };
  auto phase = [](bool a, bool b) { return a ? (b ? 2 : 1) : (b ? 3 : 0); };
  const double slope = (c1 - c0) / n;

  bool a, b, z;
  lines(c0 + slope * k0, a, b, z);
  LineFilter fa, fb, fz;
  fa.reset(a); fb.reset(b); fz.reset(z);
  int s = phase(a, b);
  const int flush = std::max(f, fz_ck) + 1;  // 最後停在原地，把濾波器清乾淨
  for (int k = k0; k < k1 + flush; ++k) {
    lines(c0 + slope * std::min(k, k1), a, b, z);
    if (k < k1) {
      a ^= g.active(A, k);
      b ^= g.active(B, k);
      z ^= g.active(Z, k);
    }
    const bool z_was = fz.out();
    const int s2 = phase(fa.step(a, f, &rejected), fb.step(b, f, &rejected));
    const bool z_now = fz.step(z, fz_ck, &rejected);
    switch ((s2 - s) & 3) {
      case 1: ++count; turn(1); break;
      case 3: --count; turn(-1); break;
      case 2: ++illegal; break;  // A、B 同時變：不知道方向，不計數
      default: break;
    }
    s = s2;
    if (z_now && !z_was) { z_latch = count; ++z_count; }
  }
}

void QuadInput::step(double c0, double c1, int n, const GlitchList& g, int f, int fz, int cpr) {
  f = std::max(f, 1);
  fz = std::max(fz, 1);
  if (std::fabs(c1 - c0) * f >= n) {  // 一格的時間比濾波還短，可能漏數，整步都逐時脈算
    window(c0, c1, n, 0, n, g, f, fz, cpr);
    return;
  }
  const double slope = (c1 - c0) / n;
  const bool z_ok = std::fabs(slope) * fz < 1;
  int at = 0;
  forWindows(g, n, std::max(f, fz) + 2, [&](int k0, int k1) {
    clean(c0 + slope * at, c0 + slope * k0, cpr, z_ok);
    window(c0, c1, n, k0, k1, g, f, fz, cpr);
    at = k1;
  });
  clean(c0 + slope * at, c1, cpr, z_ok);
}

// ---------------------------------------------------------------- 驅動器脈波輸入

int64_t PulseInput::step(int64_t p0, int64_t p1, int n, int high_ck, const GlitchList& g, int f) {
  const int64_t d = p1 - p0;
  if (d != 0) dir_ = d > 0;
  auto pos = [&](int k) { return p0 + d * k / n; };
  if (g.n == 0) return (p1 >> 32) - (p0 >> 32);

  constexpr double kOne = 4294967296.0;
  auto pul = [&](int64_t p) {  // 距離上一個脈波起點多久，決定現在是不是高電位
    if (d == 0) return false;
    const double frac = static_cast<double>(p & 0xFFFFFFFFll), rate = std::fabs(static_cast<double>(d)) / n;
    return (d > 0 ? frac : kOne - frac) / rate < high_ck;
  };
  f = std::max(f, 1);
  int64_t total = 0;
  int at = 0;
  forWindows(g, n, f + 2, [&](int k0, int k1) {
    total += (pos(k0) >> 32) - (pos(at) >> 32);
    LineFilter fp, fd;
    fp.reset(pul(pos(k0)));
    fd.reset(dir_);
    for (int k = k0; k < k1 + f + 1; ++k) {
      bool p = pul(pos(std::min(k, k1))), q = dir_;
      if (k < k1) {
        p ^= g.active(Pul, k);
        q ^= g.active(Dir, k);
      }
      const bool was = fp.out();
      const bool dir = fd.step(q, f);
      if (fp.step(p, f) && !was) total += dir ? 1 : -1;
    }
    at = k1;
  });
  return total + (p1 >> 32) - (pos(at) >> 32);
}
