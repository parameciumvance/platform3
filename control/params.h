#pragma once
#include <string>
#include <vector>

// 控制程式的參數。單位：mm、s、deg。實際值放在 config/platform.ini。
struct ControlParams {
  // 平台幾何：三支缸上端點在平台座標的位置
  double x1_mm = 0,    y1_mm = 500;
  double x2_mm = -433, y2_mm = -250;
  double x3_mm = 433,  y3_mm = -250;

  // 換算。驅動器的 OA/OB 分周要設成和命令脈波相同，FPGA 才能直接相減
  double lead_mm        = 10;
  int    counts_per_rev = 10000;

  // 範圍與運動限制（每軸）
  double soft_min_mm  = 15;
  double soft_max_mm  = 285;
  double tilt_max_deg = 12;
  double v_max        = 200;
  double a_max        = 1000;
  double j_max        = 10000;

  // 原點復歸：往縮回端找感測器，退出來，再找 Z 相
  double home_fast      = 20;
  double home_slow      = 4;
  double home_acc       = 200;
  double home_z_mm      = 30;  // 原點用的那個 Z 相，在機構座標的位置
  double home_timeout_s = 60;

  // FPGA 設定
  int    fifo_target   = 8;     // FIFO 維持幾筆（= 幾 ms 的緩衝，也是命令延遲）
  int    wdt_ms        = 20;
  int    stop_ms       = 60;
  int    di_filter_us  = 1000;
  int    enc_filter_ck = 100;   // A/B：1 µs
  int    z_filter_ck   = 200;   // Z：2 µs
  int    step_high_ck  = 80;
  int    dir_setup_ck  = 100;
  double fe_limit_mm   = 3;     // FPGA 端的跟隨誤差上限，最後一道

  // ARM 端的監控
  double stall_v_min      = 2;     // 命令速度超過這個值才判斷卡住
  int    stall_ms         = 40;
  double fe_base_mm       = 0.4;   // ARM 端的跟隨誤差上限 = base + 速度 * per_speed
  double fe_per_speed_ms  = 4;
  int    enc_noise_warn   = 3;     // 移動中，20 ms 內的方向反轉加不合法跳變次數
  int    enc_noise_fault  = 60;
  double enc_drift_warn   = 0.004; // Z 相核對的偏差
  double enc_drift_fault  = 0.05;
  double pulse_drift_warn = 0.03;  // 靜止時命令與編碼器的差
  double pulse_drift_fault= 0.3;

  double countsPerMm() const { return counts_per_rev / lead_mm; }
};

// 檢查參數彼此有沒有矛盾，例如濾波長到收不到最高速的訊號。沒問題就回傳空字串
std::string checkParams(const ControlParams& p);

// 以名稱存取參數，給設定檔和情境腳本用
struct ParamRef { const char* key; double* d; int* i; };
std::vector<ParamRef> bindParams(ControlParams& p);

// 名稱打錯會回傳 false，不會默默忽略
bool setParam(const std::vector<ParamRef>& refs, const std::string& key, const std::string& value);

// 讀 INI 的某個 [section]。失敗時 err 說明是哪一行
bool loadIni(const std::string& path, const std::string& section,
             const std::vector<ParamRef>& refs, std::string& err);
