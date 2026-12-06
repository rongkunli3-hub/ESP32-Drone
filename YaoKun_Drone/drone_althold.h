#pragma once
#include <Arduino.h>

// ============================================================================
// 定高速度环 —— 小步 1：只计算，不输出 —— 2026-12-03
//
// 控制律（与 ESP-Drone 的 altHold 同构）：
//   vz_err  = 目标垂直速度 - 实测垂直速度
//   修正量  = kp*vz_err + ki*∫vz_err dt
//   油门    = 基准 + 修正量
//
// 2026-12-03 v2：基准不再写死 0.63，改为“进入定高那一刻的手动油门”。
//   · 每次进入都用当时的实际油门起手 → 换电池、加模块导致重量变化都能自动适配
//   · 0.63 只作为初值/兜底，不再影响实际控制
//   · 进入时若手动油门 < 0.25，拒绝进入（避免在地面低油门下“卡住”）
//
// 小步 1 只把算出来的油门放进变量给网页看，
// 真正的电机输出仍然走手动油门。要真正接管，把 ALTHOLD_ACTUATE 改成 1。
//
// 安全设计：
//   · 无扰切换：进入时输出 = 当前手动油门，不会一开就窜
//   · 修正量限幅 ±0.12，总油门限幅 0.20~0.85
//   · TOF 失效 -> 自动退出
//   · 姿态超过 30 度 -> 自动退出
//   · 上锁 / 油门归零 -> 自动退出
// ============================================================================

enum AltHoldState : uint8_t {
  AH_ST_OFF     = 0,   // 未启用
  AH_ST_OK      = 1,   // 正常计算中
  AH_ST_NO_TOF  = 2,   // 测距失效，已自动退出
  AH_ST_TILT    = 3,   // 姿态超限，已自动退出
  AH_ST_LOW_THR = 4    // 进入时油门过低，拒绝进入
};

void  altholdBegin();
void  altholdUpdate(float manual_throttle, float dt);   // 每个控制周期调用
void  altholdSetEnabled(bool on);
bool  altholdEnabled();
void  altholdSetVzCmd(float mps);                       // 目标垂直速度（默认 0 = 保持）
float altholdVzCmd();
float altholdThrottle();      // 算出来的油门（仅显示）
float altholdCorrection();    // 修正量（仅显示）
float altholdBase();          // 本次进入时采用的基准油门（仅显示/调试）
uint8_t altholdState();
float altholdApplyThrottle(float manual_throttle);      // 小步2 才会真正接管