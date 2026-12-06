#include <Wire.h>

// 独立 I2C 扫描器：不会启动飞控、电机或 WiFi。
// 用途：确认 MPU6050 / BMP280 / QMC5883P / VL53L1X 到底有没有应答。
//
// 接线（S3-V1.1）：
//   I2C0: SDA=GPIO9, SCL=GPIO8  -> MPU6050(0x68), BMP280(0x76/0x77), QMC5883P(0x2C)
//   I2C1: SDA=GPIO3, SCL=GPIO4  -> VL53L1X(0x29)
//
// 打开串口监视器 115200，然后看输出。

static void scanBus(TwoWire &bus, const char *name) {
  Serial.printf("\n[%s] scanning...\n", name);
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    bus.beginTransmission(addr);
    const uint8_t err = bus.endTransmission();
    if (err == 0) {
      Serial.printf("  found 0x%02X\n", addr);
      ++found;
    }
  }
  if (found == 0) Serial.println("  (no device)");
}

static void readMpuWho() {
  Wire.beginTransmission(0x68);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) {
    Serial.println("[MPU6050] 0x68 did not ACK");
    return;
  }
  const uint8_t n = Wire.requestFrom((uint8_t)0x68, (uint8_t)1);
  if (n == 1 && Wire.available()) {
    Serial.printf("[MPU6050] WHO_AM_I = 0x%02X (expected 0x68/0x69/0x70/0x71/0x73)\n", Wire.read());
  } else {
    Serial.println("[MPU6050] 0x68 ACKed but read failed");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);  // 等 USB CDC 枚举
  Wire.begin(9, 8);
  Wire1.begin(3, 4);
  Wire.setClock(100000);
  Wire1.setClock(100000);
  Serial.println("\nI2C scanner ready");
}

void loop() {
  scanBus(Wire, "I2C0 SDA=9 SCL=8");
  readMpuWho();
  scanBus(Wire1, "I2C1 SDA=3 SCL=4");
  Serial.println("----");
  delay(2000);
}
