#pragma once
#include <cmath>
#include <cstdint>

// PCG32。不用 <random> 的分布，因為各家標準函式庫結果不同，情境就無法重現。
class Rng {
 public:
  explicit Rng(uint64_t seed = 1) : state_(seed * 6364136223846793005ull + 1442695040888963407ull) { next(); }
  uint32_t next() {
    const uint64_t old = state_;
    state_ = old * 6364136223846793005ull + 1442695040888963407ull;
    const auto xs = static_cast<uint32_t>(((old >> 18u) ^ old) >> 27u);
    const auto rot = static_cast<uint32_t>(old >> 59u);
    return (xs >> rot) | (xs << ((32 - rot) & 31));
  }
  double uniform() { return next() * (1.0 / 4294967296.0); }
  double uniform(double a, double b) { return a + (b - a) * uniform(); }
  double logUniform(double a, double b) { return a * std::pow(b / a, uniform()); }
  int poisson(double mean) {
    int k = 0;
    for (double p = std::exp(-mean), u = uniform(); u > p; ++k) u *= uniform();
    return k;
  }
 private:
  uint64_t state_;
};
