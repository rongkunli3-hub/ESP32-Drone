/**
 * @file drone_tof.ino
 * @brief VL53L1X 激光测距（只读）—— 2026-12-02 v2
 *
 * 目的：先把“测得到、测得稳、能显示”跑通，不参与任何闭环控制。
 * 依赖：Pololu VL53L1X 库（Arduino 库管理器里搜 VL53L1X，作者 Pololu）
 * 接线：VCC 3.3V / GND / SDA=GPIO3 / SCL=GPIO4 / XSHUT=3.3V
 */

#include "drone_tof.h"
#include "config.h"
#include <Wire.h>
#include <VL53L1X.h>

// 调试开关：1 = 每秒往串口打一行测距，方便台架调试；稳定后可改 0
#define TOF_SERIAL_DEBUG 1

// ---------- 量程与滤波参数 ----------
static const uint16_t kTofMinMm = 40;     // <4cm 判为饱和（贴桌面/贴脸），不是真实距离
static const uint16_t kTofMaxMm = 3000;   // Medium 模式标称 3m，超出不采信
static const uint8_t  kTofMedianN = 3;    // 3 点中值滤波（25Hz 下窗口 120ms）

static VL53L1X  s_tof;
static bool     s_present      = false;   // init 是否成功
static bool     s_valid        = false;   // 最近一帧是否有效
static uint16_t s_mm           = 0;       // 最近一帧原始距离
static uint8_t  s_status       = 255;     // RangeStatus，255 = 无数据
static uint32_t s_last_ok_ms   = 0;       // 上次有效测量的时间戳
static uint32_t s_last_poll_ms = 0;       // 上次轮询 dataReady 的时间戳
static uint32_t s_stale_ms     = 0;       // 连续无新数据的起始时间
static uint32_t s_samples      = 0;       // 新帧计数（供高度估计判断有没有新数据）

// 中值滤波环形缓冲
static uint16_t s_hist[kTofMedianN];
static uint8_t  s_hist_n = 0;             // 已填充个数（最多 kTofMedianN）
static uint8_t  s_hist_i = 0;             // 下一个写入位置
static uint16_t s_filt_mm = 0;            // 滤波输出

static void tofPushSample(uint16_t mm) {
  s_hist[s_hist_i] = mm;
  s_hist_i = (uint8_t)((s_hist_i + 1) % kTofMedianN);
  if (s_hist_n < kTofMedianN) ++s_hist_n;

  uint16_t tmp[kTofMedianN];
  for (uint8_t i = 0; i < s_hist_n; ++i) tmp[i] = s_hist[i];
  // 插入排序（n<=5，直接排序比任何技巧都快）
  for (uint8_t i = 1; i < s_hist_n; ++i) {
    const uint16_t v = tmp[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; }
    tmp[j + 1] = v;
  }
  s_filt_mm = tmp[s_hist_n / 2];
}

static void tofResetFilter() {
  s_hist_n = 0;
  s_hist_i = 0;
  s_filt_mm = 0;
}

// 用指定速率做一次完整初始化（含软复位、型号校验、连续测距配置）
static bool tofConfigure(uint32_t hz) {
  Wire1.setClock(hz);
  delay(10);
  s_tof.setTimeout(300);
  if (!s_tof.init()) return false;                  // init 内部校验 0x010F=0xEA
  s_tof.setDistanceMode(VL53L1X::Medium);           // 3m 中距模式：室内 0.3~2m 的主力
  s_tof.setMeasurementTimingBudget(33000);          // 33ms 预算：Medium 模式允许的最快档
  s_tof.startContinuous(40);                        // 周期 40ms >= 33ms 预算，约 25Hz
  return true;
}

bool tofBegin() {
  Wire1.begin(kI2c2Sda, kI2c2Scl);
  Wire1.setClock(100000);
  delay(50);                                        // 等模块上电稳定

  // 先确认 0x29 有应答，避免对着空气跑一遍几百个寄存器的初始化
  Wire1.beginTransmission(0x29);
  if (Wire1.endTransmission(true) != 0) {
    Serial.println("TOF: no ACK at 0x29 -> VL53L1X not connected (optional, continue)");
    s_present = false;
    return false;
  }

  s_tof.setBus(&Wire1);
  bool ok = tofConfigure(400000);
  if (!ok) {
    Serial.println("TOF: init failed @400kHz, retry @100kHz");
    delay(30);
    ok = tofConfigure(100000);
  }
  if (!ok) {
    Serial.println("TOF: init FAILED (wiring? XSHUT low? 3.3V?)");
    s_present = false;
    return false;
  }

  s_present    = true;
  s_valid      = false;
  s_status     = 255;
  s_mm         = 0;
  s_last_ok_ms = millis();
  s_stale_ms   = millis();
  tofResetFilter();
  Serial.println("TOF: VL53L1X ready (Medium mode, 33ms budget, 40ms period, ~25Hz)");
  return true;
}

void tofUpdate() {
  if (!s_present) return;

  const uint32_t now = millis();
  // 轮询上限 100Hz：dataReady() 只是一次单字节读，代价很小
  if ((now - s_last_poll_ms) < 10) return;
  s_last_poll_ms = now;

  if (!s_tof.dataReady()) {
    // 连续 400ms 没有新帧 => 数据过期（拔线/模块复位/XSHUT 掉了）
    if ((now - s_stale_ms) > 250) s_valid = false;
    return;
  }
  s_stale_ms = now;
  ++s_samples;

  const uint16_t mm = s_tof.read(false);            // 已确认有新数据，false 不会等待
  if (s_tof.timeoutOccurred()) {
    s_valid = false;
    return;
  }

  s_mm     = mm;
  s_status = (uint8_t)s_tof.ranging_data.range_status;

  // 双重判定：状态位正常 + 距离在合理区间（挡掉 0~1mm 的饱和值和超量程值）
  s_valid = (s_status == (uint8_t)VL53L1X::RangeValid) &&
            (mm >= kTofMinMm) && (mm <= kTofMaxMm);

  if (s_valid) {
    s_last_ok_ms = now;
    tofPushSample(mm);        // 只把有效帧送进滤波器，避免脏点污染
  }

#if TOF_SERIAL_DEBUG
  static uint32_t last_dbg_ms = 0;
  if ((now - last_dbg_ms) >= 1000) {
    last_dbg_ms = now;
    Serial.printf("TOF,mm=%u,f=%u,st=%u,ok=%d,sig=%.2f,amb=%.2f\n",
                  s_mm, s_filt_mm, s_status, s_valid ? 1 : 0,
                  s_tof.ranging_data.peak_signal_count_rate_MCPS,
                  s_tof.ranging_data.ambient_count_rate_MCPS);
  }
#endif
}

bool tofPresent()          { return s_present; }
bool tofValid()            { return s_present && s_valid; }
uint16_t tofMm()           { return s_mm; }
uint16_t tofFilteredMm()   { return s_filt_mm; }
uint8_t tofStatus()        { return s_present ? s_status : 254; }   // 254 = 未安装
uint32_t tofSamples()      { return s_samples; }
uint32_t tofAgeMs() {
  if (!s_present || s_last_ok_ms == 0) return 0xFFFFFFFFu;
  return millis() - s_last_ok_ms;
}