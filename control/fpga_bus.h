#pragma once
#include <cstdint>

// 控制程式眼中的「硬體」只有這一層。
//   DE10-Nano：MmapBus，讀寫 FPGA 的實體位址
//   PC 模擬  ：FpgaModel，讀寫模擬的暫存器
class FpgaBus {
 public:
  virtual ~FpgaBus() = default;
  virtual uint32_t rd(uint32_t off) = 0;
  virtual void     wr(uint32_t off, uint32_t value) = 0;
};
