# G4FricMotor

## 1. 模块作用 / Purpose

`G4FricMotor` 用于驱动使用 SCNU-Vanguard 自定义 CAN 协议的 STM32G4 三轮摩擦轮电调。模块通过单个标准 CAN 控制帧同步设定三路摩擦轮目标转速，并在接收回调中按接收时间戳更新三路状态码（区分正常运转 `0xA5` 与停止 `0xFF`）及在线超时状态。

`G4FricMotor` drives the three friction-wheel ESCs running the custom SCNU-Vanguard STM32G4 CAN protocol. It broadcasts three target RPM commands in one standard CAN frame and tracks per-ESC RX timestamps and status bytes (`0xA5` running, `0xFF` stopped) for online and spin-up verification.

## 2. 通信协议 / Wire Protocol

| 方向 / Direction | 标准 CAN ID | DLC | 数据布局 / Payload Layout | 说明 / Notes |
| --- | --- | --- | --- | --- |
| TX | `0x010` (`tx_id`) | `8` | `DATA[0..1]`=ID1, `DATA[2..3]`=ID2, `DATA[4..5]`=ID3（大端有符号 `int16_t`），`DATA[6..7]`=ID4 | 目标转速范围 `-10000 ~ +10000` RPM |
| RX | `0x011..0x013` (`rx_id_base + idx`) | `8` | `DATA[0]`=电机状态码（`0xA5` 正常运转 / `0xFF` 停止），`DATA[1..7]` 保留 | 反馈频率 100 Hz；`0xA5` 用于发射就绪门控 |

## 3. 构造接口 / Constructor

```cpp
explicit G4FricMotor(LibXR::CAN& can_bus,
                     const Param& param = {.tx_id = 0x010U,
                                           .rx_id_base = 0x011U,
                                           .dir_0 = 1,
                                           .dir_1 = 1,
                                           .dir_2 = -1,
                                           .max_rpm = 10000,
                                           .offline_timeout_ms = 500U})
```

### 依赖参数 / Dependencies

- `can_bus` (`LibXR::CAN&`)：BSP 注册的 CAN 总线外设引用。 / Bound `LibXR::CAN` bus peripheral reference.

### 配置参数 / Configuration Parameters (`Param`)

- `tx_id` (`uint16_t`, 默认 `0x010U`)：广播转速控制帧标准 CAN ID。 / Broadcast speed command CAN ID.
- `rx_id_base` (`uint16_t`, 默认 `0x011U`)：1~3 号电调反馈起始 CAN ID（占用连续 3 个 ID）。 / Starting feedback CAN ID for ESCs 0..2.
- `dir_0` / `dir_1` / `dir_2` (`int8_t`, 默认 `1` / `1` / `-1`)：三路电调相对正转方向符号（`>0` 取 `+1`，`<0` 取 `-1`，`0` 禁用该通道；禁用的通道输出恒为 0 且不参与 `IsOnline()` / `IsRunning()` 门控）。 / Spin direction sign per friction wheel (`+1`, `-1`, or `0` to disable that channel and exclude it from `IsOnline()` / `IsRunning()`).
- `max_rpm` (`int16_t`, 默认 `10000`)：单轮指令转速幅值上限 (RPM)。 / Maximum absolute commanded RPM.
- `offline_timeout_ms` (`uint32_t`, 默认 `500U`)：反馈离线超时判定阈值 (ms)。 / Offline timeout threshold in milliseconds.

## 4. Topic

无 / None。

## 5. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/G4FricMotor
    id: g4_fric
    args:
      - can_bus: can2
      - param:
          tx_id: 0x010
          rx_id_base: 0x011
          dir_0: 1
          dir_1: 1
          dir_2: -1
          max_rpm: 10000
          offline_timeout_ms: 500
```

## 6. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`LibXR`（无其他 XRobot 模块依赖）。
- **BSP 硬件要求 / BSP requirements**：连接三路 G4 摩擦轮电调的 1 Mbps 标准 CAN 接口（例如 `can2`）。
