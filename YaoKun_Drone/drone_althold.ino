/**
 * @file drone_althold.ino
 * @brief 定高速度环 —— 2026-12-06 v3（真油门版）
 *
 * 基准来自“进入定高那一刻的手动油门”。
 *
 * 2026-12-06 v3：
 *   · ALTHOLD_ACTUATE = 1：真正接管油门
 *   · 新增退出平滑：退出定高后，油门以 0.6/秒 的速度跟随摇杆，
 *     避免摇杆不在位时（尤其原生摇杆回中在 0.5）突然掉油门
 */

#include "drone_althold.h"
#include "drone_types.h"
#include "config.h"
#include "drone_alt.h"
#include "drone_tof.h"

// ============================================================================
// 小步切换开关
//   0 = 只计算不输出
//   1 = 真正接管油门（当前）
// ============================================================================
#define ALTHOLD_ACTUATE 1

// ---------- 可调参数 ----------
static const float kThrustBase   = 0.63f;   // 仅作初值/兜底，实际基准取进入时的手动油门
static const float kEngageMinThr = 0.25f;   // 进入定高的最低油门，低于此值拒绝进入
static const float kKp           = 0.20f;   // 比例：油门/(m/s)
static const float kKi           = 0.12f;   // 积分：油门/(m/s·s)
static const float kCorrMax      = 0.12f;   // 修正量限幅
static const float kThrMin       = 0.20f;   // 总油门下限
static const float kThrMax       = 0.85f;   // 总油门上限
static const float kTiltMaxDeg   = 30.0f;   // 姿态保护角
static const float kVzCmdMax     = 0.50f;   // 目标速度限幅（m/s）
static const float kExitSlew     = 0.60f;   // 退出定高后油门跟随摇杆的速度（油门/秒）

extern float g_roll_deg;
extern float g_pitch_deg;

static bool    s_on      = false;
static bool    s_pending = false;    // 等待“无扰切换”
static bool    s_ramping = false;    // 退出后的平滑跟随
static uint8_t s_state   = AH_ST_OFF;
static float   s_base    = 0.63f;    // 本次进入采用的基准油门
static float   s_i       = 0.0f;     // 积分项（油门单位）
static float   s_corr    = 0.0f;     // 当前修正量
static float   s_thr     = 0.0f;     // 当前算出的油门
static float   s_out     = 0.0f;     // 实际输出给混控的油门
static float   s_vz_cmd  = 0.0f;     // 目标垂直速度，默认保持

void altholdBegin() {
  s_on = false;
  s_pending = false;
  s_ramping = false;
  s_state = AH_ST_OFF;
  s_base = kThrustBase;
  s_i = 0.0f;
  s_corr = 0.0f;
  s_thr = 0.0f;
  s_out = 0.0f;
  s_vz_cmd = 0.0f;
}

void altholdSetEnabled(bool on) {
  if (on) {
    if (!s_on) {
      s_on = true;
      s_pending = true;      // 下一次 update 做无扰切换
    }
  } else {
    if (s_on) s_ramping = true;   // 从当前输出平滑回到摇杆
    s_on = false;
    s_pending = false;
    s_state = AH_ST_OFF;
    s_i = 0.0f;
    s_corr = 0.0f;
  }
}

bool altholdEnabled() { return s_on; }

void altholdSetVzCmd(float mps) {
  s_vz_cmd = clampf(mps, -kVzCmdMax, kVzCmdMax);
}

float altholdVzCmd()      { return s_vz_cmd; }
float altholdThrottle()   { return s_thr; }
float altholdCorrection() { return s_corr; }
float altholdBase()       { return s_base; }
uint8_t altholdState()    { return s_state; }

void altholdUpdate(float manual_throttle, float dt) {
  // ---------------- 未启用 ----------------
  if (!s_on) {
    if (s_ramping) {
      const float step = kExitSlew * dt;
      const float d = manual_throttle - s_out;
      if (fabsf(d) <= step) { s_out = manual_throttle; s_ramping = false; }
      else s_out += (d > 0.0f ? step : -step);
    } else {
      s_out = manual_throttle;
    }
    s_thr = manual_throttle;
    s_corr = 0.0f;
    s_state = AH_ST_OFF;
    return;
  }

  // ---------------- 无扰切换 ----------------
  if (s_pending) {
    s_pending = false;
    if (manual_throttle < kEngageMinThr) {
      s_on = false;
      s_state = AH_ST_LOW_THR;
      s_i = 0.0f;
      s_corr = 0.0f;
      s_thr = manual_throttle;
      s_out = manual_throttle;
      s_ramping = false;
      return;
    }
    s_base = manual_throttle;
    s_i = 0.0f;
    s_corr = 0.0f;
    s_thr = clampf(s_base, kThrMin, kThrMax);
    s_out = s_thr;
    s_state = AH_ST_OK;
    return;
  }

  // 保护 1：测距失效
  if (!altValid()) {
    altholdSetEnabled(false);
    s_state = AH_ST_NO_TOF;
    s_thr = manual_throttle;
    return;
  }

  // 保护 2：姿态超限
  if (fabsf(g_roll_deg) > kTiltMaxDeg || fabsf(g_pitch_deg) > kTiltMaxDeg) {
    altholdSetEnabled(false);
    s_state = AH_ST_TILT;
    s_thr = manual_throttle;
    return;
  }

  // ---------------- 速度 PI ----------------
  const float err = s_vz_cmd - altVelMps();
  float out = kKp * err + s_i;

  const bool sat_pos = (out >=  kCorrMax) && (err > 0.0f);
  const bool sat_neg = (out <= -kCorrMax) && (err < 0.0f);
  if (!sat_pos && !sat_neg) {
    s_i += kKi * err * dt;
    s_i = clampf(s_i, -kCorrMax, kCorrMax);
    out = kKp * err + s_i;
  }

  s_corr = clampf(out, -kCorrMax, kCorrMax);
  s_thr  = clampf(s_base + s_corr, kThrMin, kThrMax);
  s_out  = s_thr;
  s_state = AH_ST_OK;
}

float altholdApplyThrottle(float manual_throttle) {
#if ALTHOLD_ACTUATE
  (void)manual_throttle;
  return s_out;
#else
  return manual_throttle;
#endif
}