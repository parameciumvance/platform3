#pragma once
#include "../control/params.h"

// 「真實世界」的參數。控制程式看不到這些值，只能從 FPGA 暫存器間接知道。
// 和 [control] 分開放，才能模擬設定填錯、感測器移位這類情況。
struct SimParams {
  // 電動缸
  double stroke_mm = 300;          // 0 = 縮回端硬擋塊，stroke = 伸出端硬擋塊
  double lead_mm = 10;
  double limit_n_mm = 10, limit_p_mm = 290, home_sensor_mm = 23.7;
  double start1_mm = 38, start2_mm = 33, start3_mm = 45;
  double coulomb_n = 80, viscous = 200;          // 每軸摩擦：N、N/(m/s)
  double stop_stiffness = 2e7, stop_damping = 2e4;  // 硬擋塊：N/m、N/(m/s)
  double brake_n = 1500, brake_close_ms = 30, brake_open_ms = 40;
  double rotor_kgcm2 = 1.6;                      // 馬達轉子 + 螺桿慣量

  // 平台與負載（重心位置相對平台中心）
  double mass_kg = 240, ixx = 30, iyy = 30, cg_x_mm = 0, cg_y_mm = 0;
  double x1_mm = 0,    y1_mm = 500;
  double x2_mm = -433, y2_mm = -250;
  double x3_mm = 433,  y3_mm = -250;

  // 伺服驅動器與馬達（750 W 等級）
  double rated_nm = 2.39, peak_nm = 7.16;
  double kpp = 60;            // 位置迴路增益 1/s
  double vel_bw_hz = 60;      // 速度迴路頻寬
  double feedforward = 1;     // 速度前饋
  double cmd_filter_ms = 2;   // 位置命令平滑
  double torque_lag_ms = 0.4;
  double dev_alarm_mm = 5;    // 位置偏差警報
  double overload_s = 2;      // 300 % 扭矩能撐多久
  double pulse_filter_ns = 100;
  double dynamic_brake = 15000;  // 斷扭矩時的動態煞車 N/(m/s)，0 = 沒有
  int    counts_per_rev = 10000;

  // 接線與安全迴路
  double sensor_bounce_ms = 2;
  double relay_brake_ms = 400;   // 按下急停後多久夾煞車
  double relay_sto_ms = 450;     // 多久切斷扭矩（STO）
  int    charge_pump = 1;        // I/O 子板要收到方波才打開輸出
  double fpga_boot_ms = 300;
  double arm_ppm = 50;           // ARM 與 FPGA 時脈的頻率差
  int    seed = 1;
};

std::vector<ParamRef> bindParams(SimParams& p);
