#pragma once
// ARM 與 FPGA 之間的暫存器約定。
// 控制程式、PC 模擬、之後的 RTL 都以這份為準；要改介面，先改這裡。
// 全部是 32-bit 存取。DE10-Nano 上掛在 lightweight HPS-to-FPGA bridge。
#include <cstdint>

namespace regs {

constexpr int      kAxes       = 3;
constexpr uint32_t kBridgeBase = 0xFF200000;
constexpr uint32_t kSpan       = 0x1000;
constexpr uint32_t kId         = 0x33585850;  // "PXX3"
constexpr uint32_t kVersion    = 1;
constexpr int      kClockHz    = 100000000;   // 名稱結尾是 _CK 的參數，單位都是 10 ns
constexpr int      kFifoDepth  = 16;

// ---- 全域暫存器 ----
enum Global : uint32_t {
  ID           = 0x000,  // RO  固定為 kId；讀到別的值代表 FPGA 沒載入
  VERSION      = 0x004,  // RO
  CTRL         = 0x008,  // RW  見 Ctrl
  STATUS       = 0x00C,  // RO  bit[2:0] = MotionState，bit4 = FIFO 滿，bit5 = 方波輸出中
  FAULT        = 0x010,  // RO/W1C  鎖存的故障，見 FaultBit
  FAULT_FIRST  = 0x014,  // RO  最先發生的那一批故障（找原因看這個）
  HEARTBEAT    = 0x018,  // WO  ARM 每個週期寫不同的值；不再變化就算 ARM 掛了
  WDT_MS       = 0x01C,  // RW  看門狗時間
  TICK         = 0x020,  // RO  1 kHz 時基計數
  FIFO_LEVEL   = 0x024,  // RO  還沒執行的目標筆數
  FIFO_PUSH    = 0x028,  // WO  把三軸暫存的目標當成同一筆推進 FIFO。STOPPING、HALTED 時不收
  STOP_MS      = 0x02C,  // RW  故障時協調減速的時間（所有軸同時停）
  SNAP         = 0x030,  // WO  同一瞬間鎖存所有軸的計數，之後讀到的就是同一時刻的值
  DI           = 0x034,  // RO  濾波後的數位輸入，見 DiBit
  DI_RAW       = 0x038,  // RO  濾波前
  DO           = 0x03C,  // RW  見 DoBit
  DI_FILT_US   = 0x040,  // RW  24 V 輸入的去彈跳時間
  ENC_FILT_CK  = 0x044,  // RW  編碼器數位濾波：連續這麼多個時脈相同才採用
  STEP_HIGH_CK = 0x048,  // RW  脈波高電位寬度
  DIR_SETUP_CK = 0x04C,  // RW  方向訊號要比脈波早多久
  DI_REJ       = 0x050,  // RO  被去彈跳濾掉的次數（雜訊量的指標）
  Z_FILT_CK    = 0x054,  // RW  Z 相的濾波。Z 比 A/B 稀疏，可以設長一點，但要短於最高速時的 Z 脈寬
};

// ---- 每軸暫存器：kAxisBase + 軸 * kAxisStride + 位移 ----
constexpr uint32_t kAxisBase   = 0x100;
constexpr uint32_t kAxisStride = 0x40;
enum Axis : uint32_t {
  TGT_INT    = 0x00,  // WO  目標位置的整數脈波（int32）
  TGT_FRAC   = 0x04,  // WO  目標位置的小數部分（Q0.32）
  CMD        = 0x08,  // RO  已送出的脈波數（int32，SNAP 鎖存）
  ENC        = 0x0C,  // RO  編碼器計數（int32，SNAP 鎖存）
  Z_LATCH    = 0x10,  // RO  最近一次 Z 相時的編碼器計數
  Z_COUNT    = 0x14,  // RO  看過幾次 Z 相
  HOME_LATCH = 0x18,  // RO  原點感測器最近一次變化時的編碼器計數
  HOME_COUNT = 0x1C,  // RO  原點感測器變化次數
  ENC_ERR    = 0x20,  // RO  A、B 同時變化的次數（不合法的跳變）
  ENC_REJ    = 0x24,  // RO  被編碼器濾波擋掉的毛刺數
  FE_LIMIT   = 0x28,  // RW  跟隨誤差上限（脈波）
  PRELOAD    = 0x2C,  // WO  IDLE 時把脈波計數設成指定值，同時清空 FIFO
  ENC_REV    = 0x30,  // RO  計數方向反轉的次數。等速移動時不該反轉，會反轉就是毛刺穿過濾波了。
                      //     毛刺跨過另一相的邊緣時會無聲地差 4 格，ENC_ERR 看不出來，要靠這個
};
constexpr uint32_t axis(int n, uint32_t off) {
  return kAxisBase + static_cast<uint32_t>(n) * kAxisStride + off;
}

enum Ctrl : uint32_t {
  kCtrlOutEn = 1u << 0,  // 持續送方波，讓 I/O 子板打開輸出
  kCtrlRun   = 1u << 1,  // 開始消化 FIFO；RUN 期間 ARM 必須持續餵資料
  kCtrlStop  = 1u << 2,  // 寫 1：立刻協調減速（ARM 自己判斷出故障時用）
};

// FIFO 進入 STOPPING 時清空，到回到 IDLE 之前都不收資料。ARM 的一個週期不是一瞬間做完的，
// 可能 FPGA 已經停機，它還在推這個週期剩下的目標；留著的話，下次啟動第一件事就是跳回舊位置。
enum MotionState : uint32_t {
  kIdle     = 0,
  kRun      = 1,
  kStopping = 2,  // FPGA 自己帶著三軸減速，不需要 ARM
  kHalted   = 3,  // 已停住，等 ARM 清故障
};
constexpr uint32_t kStatusStateMask = 0x7;
constexpr uint32_t kStatusFifoFull  = 1u << 4;
constexpr uint32_t kStatusOutOn     = 1u << 5;

enum FaultBit : uint32_t {
  kFaultUnderrun = 1u << 0,   // FIFO 空了
  kFaultWatchdog = 1u << 1,   // ARM 心跳停了
  kFaultEstop    = 1u << 2,
  kFaultArmStop  = 1u << 3,   // ARM 要求停
  kFaultFollow0  = 1u << 4,   // bit4..6：各軸跟隨誤差過大
  kFaultAlarm0   = 1u << 8,   // bit8..10：各軸驅動器警報
  kFaultLimit0   = 1u << 12,  // bit12..14：各軸往極限方向移動時碰到極限開關
};

// 數位輸入：每軸 8 bit。極限與警報用常閉接點，斷線會被當成觸發。
enum DiBit : uint32_t {
  kDiLimPOk   = 1u << 0,
  kDiLimNOk   = 1u << 1,
  kDiHome     = 1u << 2,
  kDiAlarmOk  = 1u << 3,
  kDiReady    = 1u << 4,  // 伺服已激磁而且煞車已放開
  kDiEstopOk  = 1u << 24,
  kDiSafetyOk = 1u << 25, // 安全繼電器閉合，STO 沒有作用
};
constexpr uint32_t di(int n, uint32_t bit) { return bit << (8 * n); }

constexpr uint32_t doServoOn(int n)    { return 1u << n; }
constexpr uint32_t doAlarmReset(int n) { return 1u << (8 + n); }

}  // namespace regs
