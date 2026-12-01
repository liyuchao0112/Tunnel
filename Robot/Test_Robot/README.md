# TEST_ROBOT：双 IMU 测试

同时读取：

- **板上 BMI088**（SPI2）→ USB CDC **虚拟串口 0**，帧 ID `0x10`
- **外接 PolarisM1**（UART7）→ USB CDC **虚拟串口 0**，帧 ID `0x11`
- **PolarisM1 配置指令应答** → USB CDC **虚拟串口 2**，文本日志，帧 ID `0x20`

固件以 100 Hz 只发送姿态角 `yaw/pitch/roll`（12 B 数据帧）；PC 端 `tools/dual_imu_monitor.py` 同时解析两路并显示，并打印 CDC1 的配置应答日志。

## 硬件连接

| 设备 | 连接 | 说明 |
|---|---|---|
| BMI088 | SPI2 + CS1 | 板上 IMU；`CS1_ACCEL` / `CS1_GYRO` |
| PolarisM1 | UART7 | 921600 8N1；模块 TX→MCU RX，模块 RX→MCU TX，共地 |
| PC | USB | 设备枚举为两个 CDC 串口：`PYRo CDC 0`（数据）、`PYRo CDC 1`（配置日志） |

PolarisM1 默认配置：

```cpp
direct      = 9;      // 1..24，按实际安装方向修改
rate_hz     = 500;    // 主动模式
passive     = false;  // 主动连续上报
active_mask = CHAN_ALL;
send_config = true;   // 上电下发 0x01/0x02
```

BMI088 默认 `DIRECT_1`；如果板子安装方向不同，改 `onboard_cfg.direct`。

如果模块接的是 CAN 而不是 UART，把 `pyro_dual_imu_test.cpp` 里的：

```cpp
static polaris_m1_uart_t polaris_link(bsp_uart::get_uart7());
```

换成：

```cpp
static polaris_m1_can_t polaris_link(bsp_can::get_can3(), 1U);
```

并包含 `pyro_polaris_m1_can.h` / `pyro_bsp_can.h`。

## 构建

```powershell
cmake -S . -B build-test -G Ninja -DROBOT_ID=0
cmake --build build-test --parallel
```

烧录后重新插拔 USB，PC 应出现两个串口。

## PC 端

```powershell
python -m pip install pyserial

python tools/dual_imu_monitor.py --list
python tools/dual_imu_monitor.py --port0 COM7 --port1 COM9
```

输出示例：

```text
PYRo dual-IMU monitor   (CDC0: 0x10 BMI / 0x11 Polaris, CDC1: cfg log)
BMI088 [CDC0]  age=  12.3ms  yaw= +12.34 pitch=  -1.20 roll=  +0.50 deg
Polaris [CDC0] age=  10.1ms  yaw= +45.00 pitch=  +2.00 roll=  -1.00 deg
frames: CDC0 good=1234 bad=0 | CDC1 good=2 bad=0
--- config response log ---
16:52:31 Polaris cfg resp MODE code=0x81 data=81 01 F4 01 07 00 00 00 tick=1234
```

- `age` 是 PC 距最近一帧的时间；
- 任一路未接/未初始化时显示 `waiting for data ...`；
- 超过 200 ms 没有新的有效姿态时显示 `stale`；
- 姿态无效时固件不发帧；
- `bad` 是 CRC 或帧头错误的计数；
- `--port1` 可选；不填则只显示两路数据，不显示配置日志。

## 固件数据格式

USB CDC 帧由 `usb_cdc_drv_t::send()` 封装：

```text
A5 | frame_id | len_lo | len_hi | crc8 | payload[len] | crc16_lo | crc16_hi
```

- CDC0 数据：
  - `frame_id = 0x10`：BMI088
  - `frame_id = 0x11`：PolarisM1
- CDC1 配置日志：
  - `frame_id = 0x20`：UTF-8 文本
- `crc8`：CRC-8/MAXIM（poly 0x8C 反射，init 0xFF），覆盖前 4 字节
- `crc16`：CRC-16/KERMIT（poly 0x8408 反射，init 0xFFFF），覆盖 header + payload
- 多字节小端

`payload` 固定 12 B：

| 偏移 | 类型 | 含义 |
|---:|---|---|
| 0 | `float` | `yaw`，rad |
| 4 | `float` | `pitch`，rad |
| 8 | `float` | `roll`，rad |

数据未就绪或超过 `stale_ms` 时不发送这一帧，脚本会显示 `waiting` / `stale`。不再发送四元数、角速度、加速度。

CDC1 的 `0x20` 帧是 UTF-8 文本，例如：

```text
Polaris cfg resp MODE code=0x81 data=81 01 F4 01 07 00 00 00 tick=1234
```

对应 0x81（模式）、0x82（方向）、0x83（bad mask）三种应答。

## 运行中修改 Polaris 配置

`polaris_m1_drv_t` 支持在任务上下文里动态改配置，不需要重新初始化：

```cpp
// 测试里通过 dual_imu_polaris_ins() 拿到 INS 指针
ins_drv_t *ins = dual_imu_polaris_ins();
if (ins != nullptr)
{
    // 切被动模式
    ins->set_passive(true);

    // 改主动上报频率
    ins->set_rate(100U);

    // 改 CAN 主动上报通道（UART 忽略）
    ins->set_active_mask(polaris_m1::CHAN_ALL);

    // 改安装方向 1..24
    ins->set_direction(9U);

    // 或一次性应用整套配置；只下发发生变化的命令
    imu_runtime_config_t cfg;
    cfg.set_passive = true;
    cfg.passive     = true;
    cfg.set_rate    = true;
    cfg.rate_hz     = 100U;
    ins->apply_config(cfg);
}
```

应用层不再直接接触 `polaris_m1_drv_t`：

- `ins_drv_t` 的 `apply_config()` / `set_*()` 会转发给底层 IMU；
- 原始类或不支持动态配置的 IMU 由基类默认实现返回 `PYRO_NOT_FOUND`，应用层可以选择忽略；
- `imu_raw_drv` / `imu_fused_drv` 都提供了同一组虚接口，具体驱动按需覆盖。

说明：

- `apply_config()` / `set_*()` 内部会串行化命令，不要在中段里调用；
- 只发送变化的 0x01（模式/频率/掩码）或 0x02（方向）；
- 方向改变会让模块重新输出姿态，INS 可能需要重新对准；
- 切到被动后当前测试任务不会自动发 0x03；要在任务里周期调用 `ins_drv_t::request()` 或 `polaris.request()`；
- `config()` 返回的是配置副本。

## 运行时行为

```text
start_mission_planer_task
  └─ pyro_init_thread
       ├─ dwt_drv_t::init(480)
       ├─ dual_imu_test_init()
       │    ├─ usb_cdc_drv_t::init("PYRO-DUAL-IMU")
       │    ├─ BMI088 SPI2 → ins_drv_t("ins_onboard")
       │    └─ PolarisM1 UART7 → ins_drv_t("ins_polaris")
       └─ xTaskCreate(dual_imu_test_task)
            ├─ 100 Hz：BMI088 → CDC0（0x10）
            ├─ 100 Hz：PolarisM1 → CDC0（0x11）
            └─ 轮询配置应答 → CDC1（0x20，文本日志）
```

BMI088 的零偏默认填 0；需要更准确的姿态时，在 `dual_imu_test_init()` 里填入实测 `gx_offset/gy_offset/gz_offset/g_norm`。

## 文件

- `pyro_mission_planer.cpp`：覆盖 CubeMX 的 weak `start_mission_planer_task`
- `pyro_init_thread.cpp`：DWT、双 IMU 初始化、测试任务
- `pyro_dual_imu_test.cpp`：USB CDC 输出与 100 Hz 采样
- `pyro_dual_imu_test.h`：对外声明
- `tools/dual_imu_monitor.py`：PC 端双串口解析/显示
- `tools/requirements.txt`：PC 端依赖
