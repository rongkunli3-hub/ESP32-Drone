/**
 * @file drone_alt.ino
 * @brief 高度估计（只读）—— 2026-12-03
 *
 * 输出离地距离 pos_z 和垂直速度 vel_z，仅供网页显示与后续定高使用。
 * 本文件不接触油门、PID 或电机输出。
 */

#include "drone_alt.h"
#include "drone_tof.h"

// ---------- 滤波参数 ----------
// kAltAlpha：每个 TOF 帧对位置修正的权重。25Hz 下 0.45 约等于 τ≈70ms 的低通。
// kAltVelAlpha：速度低通权重。0.25 约等于 τ≈120ms，用来压掉差分的毛刺。
static const float kAltAlpha        = 0.45f;
static const float kAltVelAlpha     = 0.25f;
static const uint32_t kAltStaleMs   = 300;    // 超过 300ms 没新有效帧就判失效
static const uint32_t kAltRealignMs = 300;    // 断档超过 300ms 直接重新对齐，避免慢爬

static bool     s_init         = false;
static float    s_z            = 0.0f;   // 离地距离（m）
static float    s_vz           = 0.0f;   // 垂直速度（m/s）
static uint32_t s_last_cnt     = 0;      // 上次处理的 TOF 帧号
static uint32_t s_last_ms      = 0;      // 上次处理帧的时间
static uint32_t s_last_valid_ms = 0;     // 上次有效帧的时间

static void altCoreReset() {
  s_init  = false;
  s_z     = 0.0f;
  s_vz    = 0.0f;
  s_last_cnt = tofSamples();
  s_last_ms  = millis();
  s_last_valid_ms = 0;
}

bool altBegin() {
  altCoreReset();
  return true;
}

void altReset() {
  altCoreReset();
}

void altUpdate() {
  const uint32_t cnt = tofSamples();
  if (cnt == s_last_cnt) return;          // 没有新帧，什么都不做
  s_last_cnt = cnt;

  const uint32_t now = millis();
  const uint32_t dms = now - s_last_ms;
  s_last_ms = now;

  if (!tofValid()) {
    s_vz = 0.0f;                          // 无效帧：速度清零，位置保留
    return;
  }
  s_last_valid_ms = now;

  const float raw = (float)tofFilteredMm() * 0.001f;   // mm -> m

  if (!s_init) {                          // 第一帧有效数据：直接对齐
    s_z = raw;
    s_vz = 0.0f;
    s_init = true;
    return;
  }

  if (dms > kAltRealignMs) {              // 断档太久：重新对齐
    s_z = raw;
    s_vz = 0.0f;
    return;
  }

  float dt = (float)dms * 0.001f;
  if (dt < 0.02f) dt = 0.02f;             // 防止极小 dt 放大差分噪声

  const float z_prev = s_z;
  s_z += kAltAlpha * (raw - s_z);         // 位置低通
  const float v_inst = (s_z - z_prev) / dt;
  s_vz += kAltVelAlpha * (v_inst - s_vz); // 速度低通
}

bool altValid() {
  if (!s_init) return false;
  if (!tofValid()) return false;
  return (millis() - s_last_valid_ms) < kAltStaleMs;
}

float altPosM()     { return s_z; }
float altVelMps()   { return s_vz; }