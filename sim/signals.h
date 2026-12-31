#pragma once
// 訊號線層級的模型：毛刺、FPGA 的編碼器輸入、驅動器的脈波輸入。
//
// 沒有毛刺的時段直接用算術算計數；有毛刺的時段才逐時脈（10 ns）模擬
// 濾波器與解碼器。兩條路徑在沒有雜訊時結果相同（見 tests/unit_tests.cpp）。
#include <cstdint>

struct Glitch { int start, width; uint8_t line; };  // 單位：10 ns 時脈

struct GlitchList {
  static constexpr int kMax = 64;
  Glitch g[kMax];
  int n = 0;
  void clear() { n = 0; }
  // 寬度超過步長會截短；尾巴超出步長就往前挪，讓整個毛刺落在同一步內
  void add(uint8_t line, int start, int width, int step_ck);
  void sort();
  bool active(uint8_t line, int k) const;
};

// 連續 n 個時脈都和目前輸出不同，才改變輸出
class LineFilter {
 public:
  void reset(bool level) { out_ = level; cnt_ = 0; }
  bool step(bool raw, int n, uint32_t* rejected = nullptr) {
    if (raw == out_) {
      if (cnt_ > 0 && rejected) ++*rejected;
      cnt_ = 0;
    } else if (++cnt_ >= n) {
      out_ = raw;
      cnt_ = 0;
    }
    return out_;
  }
  bool out() const { return out_; }
 private:
  bool out_ = false;
  int  cnt_ = 0;
};

// FPGA 的 A/B/Z 輸入：數位濾波 + 四倍頻解碼 + Z 相鎖存
class QuadInput {
 public:
  enum Line : uint8_t { A, B, Z };
  // 編碼器在 n 個時脈內從 c0 等速走到 c1（單位 count）
  void step(double c0, double c1, int n, const GlitchList& g, int filter_ck, int z_filter_ck, int cpr);

  int32_t  count = 0, z_latch = 0;
  uint32_t z_count = 0, illegal = 0, rejected = 0, reversals = 0;

 private:
  void clean(double c0, double c1, int cpr, bool z_ok);
  void window(double c0, double c1, int n, int k0, int k1, const GlitchList& g, int f, int fz, int cpr);
  void turn(int d) { if (last_dir_ && d != last_dir_) ++reversals; last_dir_ = d; }
  int last_dir_ = 0;
};

// 驅動器的脈波 + 方向輸入
class PulseInput {
 public:
  enum Line : uint8_t { Pul, Dir };
  // FPGA 的脈波位置在 n 個時脈內從 p0 等速走到 p1（Q32.32），回傳驅動器數到的脈波數
  int64_t step(int64_t p0, int64_t p1, int n, int high_ck, const GlitchList& g, int filter_ck);

 private:
  bool dir_ = true;
};
