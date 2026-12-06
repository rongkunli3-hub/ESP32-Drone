#include <Wire.h>

// ================== VL53L0X / VL53L1X 识别器 ==================
// 两者 I2C 地址都是 0x29，普通扫描区分不出来，必须读芯片内部的型号寄存器：
//   VL53L0X : 寄存器 0xC0 = 0xEE（Revision 在 0xC2）
//   VL53L1X : 16 位寄存器 0x010F = 0xEA，0x0110 = 0xCC，0x0111 = 版本
//
// 接线（YaoKun S3-V1.1 的 I2C1，就是板上丝印 LASER / TOF 那个座）：
//   VCC   -> 3.3V
//   GND   -> GND
//   SDA   -> GPIO3   (丝印 SDA)
//   SCL   -> GPIO4   (丝印 SCL)
//   XSHUT -> 3.3V    (模块有这个脚的话，必须接高电平，否则芯片一直处于关断)
//
// 上传后打开串口监视器，波特率 115200。
// 注意：本程序不会启动飞控、电机、WiFi，可以放心在桌面上测试。

static bool rd8(uint8_t addr, uint8_t reg, uint8_t *out) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  if (Wire1.endTransmission(true) != 0) return false;
  delayMicroseconds(300);
  if (Wire1.requestFrom((int)addr, 1, (int)true) != 1) return false;
  if (!Wire1.available()) return false;
  *out = Wire1.read();
  return true;
}

static bool rd16(uint8_t addr, uint16_t reg, uint8_t *out) {
  Wire1.beginTransmission(addr);
  Wire1.write((uint8_t)(reg >> 8));
  Wire1.write((uint8_t)(reg & 0xFF));
  if (Wire1.endTransmission(true) != 0) return false;
  delayMicroseconds(300);
  if (Wire1.requestFrom((int)addr, 1, (int)true) != 1) return false;
  if (!Wire1.available()) return false;
  *out = Wire1.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);              // 等 USB CDC 枚举
  Wire1.begin(3, 4);
  Wire1.setClock(100000);
  Serial.println();
  Serial.println("=== TOF ID test ===  I2C1: SDA=3 SCL=4 @100kHz");
}

void loop() {
  Wire1.beginTransmission(0x29);
  const uint8_t ack = Wire1.endTransmission(true);

  if (ack != 0) {
    Serial.printf("RESULT: NO ACK at 0x29 (err=%u) -> check 3.3V / GND / SDA=3 / SCL=4 / XSHUT=3.3V\n", ack);
    delay(1500);
    return;
  }

  // 先读 L0X 的 8 位型号寄存器：这一步对 L1X 也无害
  uint8_t l0_model = 0, l0_rev = 0;
  const bool ok_l0 = rd8(0x29, 0xC0, &l0_model);
  if (ok_l0) rd8(0x29, 0xC2, &l0_rev);

  if (ok_l0 && l0_model == 0xEE) {
    Serial.printf("L0X 0xC0=0xEE (rev 0xC2=0x%02X)\n", l0_rev);
    Serial.println("RESULT: VL53L0X  (V2 只是模块版本，芯片依旧是 L0X)");
    delay(1500);
    return;
  }

  // 不是 L0X，再按 L1X 的 16 位寄存器读
  uint8_t l1_model = 0, l1_type = 0, l1_mask = 0;
  const bool ok_m = rd16(0x29, 0x010F, &l1_model);
  const bool ok_t = rd16(0x29, 0x0110, &l1_type);
  const bool ok_k = rd16(0x29, 0x0111, &l1_mask);

  Serial.printf("L0X 0xC0 read=%s val=0x%02X (expect 0xEE)\n", ok_l0 ? "ok" : "FAIL", l0_model);
  Serial.printf("L1X 0x010F=%s 0x%02X (expect 0xEA)\n", ok_m ? "ok" : "FAIL", l1_model);
  Serial.printf("L1X 0x0110=%s 0x%02X (expect 0xCC)\n", ok_t ? "ok" : "FAIL", l1_type);
  Serial.printf("L1X 0x0111=%s 0x%02X\n", ok_k ? "ok" : "FAIL", l1_mask);

  if (ok_m && l1_model == 0xEA && ok_t && l1_type == 0xCC) {
    Serial.println("RESULT: VL53L1X");
  } else if (ok_m && l1_model == 0xEA) {
    Serial.println("RESULT: VL53L1X (model ok, type mismatch - still L1X family)");
  } else {
    Serial.println("RESULT: Unknown - 0x29 ACKs but ID does not match L0X or L1X");
  }
  delay(1500);
}
