# 本仓库相对原作的改动说明

> 本仓库是个人课程项目，基于 **[YaoKunS/ESP32-Drone](https://github.com/YaoKunS/ESP32-Drone)**
> （提交 `56595cd`）继续开发。原作又是 [espressif/esp-drone](https://github.com/espressif/esp-drone)
> 的中文整理版，飞控内核源自 Crazyflie，均遵循 **GPL-3.0**。
>
> 本仓库的修改同样以 **GPL-3.0** 发布。

---

## 一、一句话概括

**在原作「自稳定」的基础上，补上了 VL53L1X 激光定高闭环，并改进了网页遥控、蜂鸣器和若干稳定性问题。**

原作只做到姿态自稳定（松杆回平），高度靠手控；本仓库现在可以：

```text
手动起飞 → 升到 40cm 以上 → 按 F 进入定高 → 松手保持高度
```

---

## 二、新增功能

| 功能 | 说明 | 入口 |
|---|---|---|
| **激光定高** | VL53L1X 测距 + 高度估计 + 速度 PI 闭环 | 网页「定高」开关或 **F 键** |
| **实时测距显示** | 原始值 / 滤波值 / 离地距离 / 垂直速度 / 定高油门 | 遥控页遥测卡片 |
| **蜂鸣器音量** | 默认全局静音，可在设置页开启并调节 0~100% | 设置页 |
| **全部灯光开关** | 一键关闭所有 LED，省电 | 设置页 |
| **WiFi 凭据模板** | `wifi_secrets.example.h`，真实密码不入库 | — |
| **文档与工具** | `user_docs/`（焊接、故障记录、交接）、`user_tools/`（I2C 扫描、TOF 识别） | — |

---

## 三、文件清单

### 新增文件

| 文件 | 作用 |
|---|---|
| `YaoKun_Drone/drone_tof.h/.ino` | VL53L1X 只读测距驱动（Medium 模式 / 33ms 预算 / 25Hz / 40mm 下限 / 3 点中值） |
| `YaoKun_Drone/drone_alt.h/.ino` | 高度估计，输出 `pos_z`（离地距离）与 `vel_z`（垂直速度） |
| `YaoKun_Drone/drone_althold.h/.ino` | 定高速度环（PI + 无扰切换 + 退出平滑 + 多重保护） |
| `YaoKun_Drone/ledc_compat.h` | Arduino-ESP32 **2.x / 3.x** LEDC API 兼容层 |
| `YaoKun_Drone/wifi_secrets.example.h` | WiFi 凭据模板（真实 `wifi_secrets.h` 已 gitignore） |
| `user_docs/` | 焊接位号表、顺序焊接清单、项目总结、硬件故障记录、实物照片 |
| `user_tools/I2C_Scanner` | 独立 I2C 扫描器（检查 MPU/BMP/QMC 地址） |
| `user_tools/TOF_ID` | VL53L0X / VL53L1X 型号识别器 |

### 修改文件

| 文件 | 改动 |
|---|---|
| `YaoKun_Drone.ino` | 引入 tof/alt/althold；setup 与主循环各加调用；控制循环改为「手动油门 → 定高输出」；`/version` 标识 |
| `telemetry.ino` | 新增 `tof_p/tof_ok/tof_mm/tof_f/tof_st`、`alt_ok/alt_m/vz`、`ah_on/ah_thr/ah_corr/ah_base/ah_st` |
| `drone_web_ui.h` | 定高开关（含 F 键）、测距/高度/定高显示、蜂鸣器音量、灯光开关、WebSocket 重连优化 |
| `rc.ino` | 新增 `ALTHOLD,0/1` 指令；蜂鸣器静音/音量指令 |
| `failsafe.ino` | 上锁时强制退出定高 |
| `hardware.ino` | 电机/LED/蜂鸣器 PWM 改走兼容层；IMU 探测改 STOP + 重试 |
| `drone_buzzer.h` | 静音开关 + 音量 PWM（LEDC ch6 / GPIO39 / 20kHz） |
| `drone_led.h` | 全部灯光开关（关闭时三路清零） |
| `storage.ino` / `drone_types.h` | 新增 NVS 键与运行配置字段 |
| `config.h` | 超时/限幅等常量补充 |
| `.gitignore` | 排除 `wifi_secrets.h` 与编译产物 |

---

## 四、定高是怎么实现的

```text
VL53L1X（25Hz）
   ↓ 距离
drone_alt：距离低通 + 差分测速  →  pos_z / vel_z
   ↓
drone_althold：PI 速度环
   误差  = 0（目标垂直速度） − vel_z
   修正  = kp × 误差 + ki × ∫误差
   油门  = 基准 + 修正
   ↓
原有混控（X 型四轴） → 四个电机
```

关键设计：

| 设计 | 原因 |
|---|---|
| **基准 = 进入定高那一刻的手动油门** | 换电池、加模块导致重量变化时无需重新标定 |
| **无扰切换** | 进入瞬间输出正好等于当前油门，不会窜 |
| **退出平滑（0.6/秒）** | 避免摇杆回中（0.5）时油门骤降 |
| **修正量限幅 ±0.12、总油门 0.20~0.85** | 防止 PID 异常导致满油门 |
| **40mm 下限判定** | 模块贴桌面时输出 0~1mm 且状态正常，属饱和，必须挡掉 |
| **测距失效 / 姿态 >30° / 上锁 / 油门归零 → 自动退出** | 失效降级 |

参数位置：`YaoKun_Drone/drone_althold.ino` 顶部（`kKp`、`kKi`、`kCorrMax` 等）。

---

## 五、编译与烧录

| 项目 | 设置 |
|---|---|
| 开发环境 | Arduino IDE（或 arduino-cli） |
| 开发板核心 | **Arduino-ESP32 2.0.17**（本工程已用 `ledc_compat.h` 兼容 3.x） |
| 开发板 | ESP32S3 Dev Module |
| Flash | 16MB |
| PSRAM | OPI PSRAM |
| USB CDC On Boot | Enabled |
| 打开的文件 | `YaoKun_Drone/YaoKun_Drone.ino` |
| 串口 | 115200 |

> 若上传在 921600 下出现 `Write timeout`，把 Upload Speed 降到 **115200**。

---

## 六、已知限制

1. **定高建议在 40cm 以上使用**：低空受地面效应影响，增益变大，容易上下振荡。
2. **水平漂移无法抑制**：定高只控制垂直方向；水平位置需要光流（PMW3901）或 GPS，尚未实现。
3. **TOF 盲区**：离地 4cm 以内测不到；地面到传感器的安装高度约 1cm，所以起飞初段无高度数据。
4. **无磁力计**：航向靠陀螺积分，会缓慢漂移。

## 七、后续计划

- [ ] PMW3901 光流（只读 → 速度 → 定点）
- [ ] QMC5883P 磁力计（航向保持）
- [ ] 定高增益随高度调度（改善低空振荡）

---

## 八、相关文档

- `user_docs/项目总结与交接_2026-11-26.md` — 引脚、协议、采购与路线图
- `user_docs/S3-V1.1焊接位号对照表.md` — 每个元件的位号与方向
- `user_docs/硬件故障记录.md` — 实际发生的硬件故障与排查过程