#pragma once

/**
 * @file ledc_compat.h
 * @brief ESP32 Arduino 核心 2.x / 3.x 的 LEDC API 兼容层
 *
 * 背景：
 *   - Arduino-ESP32 2.x：ledcSetup(channel, freq, res) + ledcAttachPin(pin, channel)
 *                       ledcWrite(channel, duty)
 *   - Arduino-ESP32 3.x：ledcAttachChannel(pin, freq, res, channel)
 *                       ledcWrite(pin, duty)
 *
 * 本工程原来只写了 3.x 的写法，在 2.x 上会报
 * "'ledcAttachChannel' was not declared in this scope"。
 * 这里用版本宏在编译期切换，两种核心都能用。
 */

#include <Arduino.h>
#include <esp32-hal-ledc.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define LEDC_COMPAT_NEW_API 1
#else
  #define LEDC_COMPAT_NEW_API 0
#endif

/**
 * @brief 绑定引脚到指定 LEDC 通道
 * @return true=成功，false=失败
 */
static inline bool ledcAttachChannelCompat(uint8_t pin, uint32_t freq,
                                           uint8_t resolution, uint8_t channel) {
#if LEDC_COMPAT_NEW_API
    return ledcAttachChannel(pin, freq, resolution, channel);
#else
    const uint32_t actual_freq = ledcSetup(channel, freq, resolution);
    if (actual_freq == 0) return false;
    ledcAttachPin(pin, channel);
    return true;
#endif
}

/**
 * @brief 写 PWM 占空比
 * @param pin     引脚号（3.x 使用）
 * @param channel 通道号（2.x 使用）
 * @param duty    占空比，0 ~ (2^resolution - 1)
 *
 * 注意：2.x 的 ledcWrite() 第一个参数是通道号，不是引脚号；
 *       不能直接写 ledcWrite(pin, duty)，否则会把 GPIO 号当成通道号。
 */
static inline void ledcWriteCompat(uint8_t pin, uint8_t channel, uint32_t duty) {
#if LEDC_COMPAT_NEW_API
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}
