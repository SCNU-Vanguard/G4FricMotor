#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: G4 三轮摩擦轮电调 CAN 驱动：CAN 0x010 下发三路目标转速，0x011~0x013 接收状态与在线检测 / G4 tri-wheel friction ESC CAN driver
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "can.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "timebase.hpp"

/**
 * @brief G4 三轮摩擦轮 CAN 驱动。
 *        TX 0x010 一次下发 3 路大端有符号 int16_t 目标 RPM；
 *        RX 0x011~0x013 首字节为电调状态码。
 */
class G4FricMotor
{
 public:
  static constexpr uint8_t MOTOR_COUNT = 3U;
  static constexpr uint8_t STATUS_RUNNING = 0xA5U;
  static constexpr uint8_t STATUS_STOPPED = 0xFFU;

  struct Param
  {
    uint16_t tx_id = 0x010U;         ///< 广播转速命令标准 CAN ID
    uint16_t rx_id_base = 0x011U;    ///< 反馈起始标准 CAN ID（依次占 3 个）
    int8_t dir_0 = 1;                ///< 1 号轮方向 (+1/-1)
    int8_t dir_1 = 1;                ///< 2 号轮方向 (+1/-1)
    int8_t dir_2 = -1;               ///< 3 号轮方向 (+1/-1)
    int16_t max_rpm = 10000;         ///< 单轮转速指令幅值上限 (RPM)
    uint32_t offline_timeout_ms = 500U;  ///< 反馈离线超时阈值 (ms)
  };

  explicit G4FricMotor(LibXR::CAN& can_bus,
                       const Param& param = {.tx_id = 0x010U,
                                             .rx_id_base = 0x011U,
                                             .dir_0 = 1,
                                             .dir_1 = 1,
                                             .dir_2 = -1,
                                             .max_rpm = 10000,
                                             .offline_timeout_ms = 500U})
      : can_(std::addressof(can_bus)),
        param_(param),
        dirs_{ClampDir(param.dir_0), ClampDir(param.dir_1), ClampDir(param.dir_2)}
  {
    auto rx_callback = LibXR::CAN::Callback::Create(
        [](bool in_isr, G4FricMotor* self, const LibXR::CAN::ClassicPack& pack)
        { RxCallback(in_isr, self, pack); },
        this);

    can_->Register(rx_callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, param_.rx_id_base,
                   static_cast<uint16_t>(param_.rx_id_base + MOTOR_COUNT - 1U));
  }

  /**
   * @brief 拉取所有接收快照并更新在线时间戳与状态码。
   */
  void Update()
  {
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
      TimedPack timed;
      if (slots_[i].frame.LoadLatest(timed))
      {
        status_codes_[i] = timed.pack.data[0];
        has_rx_[i] = true;
        last_rx_time_[i] = timed.rx_us;
      }
    }
  }

  /**
   * @brief 设定三轮目标转速（统一正转速度，内部按 dir_0/1/2 施加正负号）。
   */
  void SetTargetRpm(float rpm)
  {
    if (!std::isfinite(rpm))
    {
      Stop();
      return;
    }
    const int32_t mag = static_cast<int32_t>(
        std::clamp(rpm, -static_cast<float>(param_.max_rpm),
                   static_cast<float>(param_.max_rpm)));
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
      target_rpm_[i] = static_cast<int16_t>(
          std::clamp(mag * static_cast<int32_t>(dirs_[i]),
                     -static_cast<int32_t>(param_.max_rpm),
                     static_cast<int32_t>(param_.max_rpm)));
    }
  }

  /**
   * @brief 清零三轮目标转速。
   */
  void Stop() { target_rpm_.fill(0); }

  /**
   * @brief 打包并发送 0x010 控制帧。
   */
  void Send()
  {
    LibXR::CAN::ClassicPack tx_pack{};
    tx_pack.id = param_.tx_id;
    tx_pack.type = LibXR::CAN::Type::STANDARD;
    tx_pack.dlc = 8;

    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
      const uint16_t raw = static_cast<uint16_t>(target_rpm_[i]);
      tx_pack.data[2U * i] = static_cast<uint8_t>((raw >> 8) & 0xFFU);
      tx_pack.data[2U * i + 1U] = static_cast<uint8_t>(raw & 0xFFU);
    }

    const bool is_stop =
        (target_rpm_[0] == 0) && (target_rpm_[1] == 0) && (target_rpm_[2] == 0);
    const uint8_t max_attempts = is_stop ? 3U : 1U;
    for (uint8_t attempt = 0U; attempt < max_attempts; ++attempt)
    {
      if (can_->AddMessage(tx_pack) == LibXR::ErrorCode::OK)
      {
        break;
      }
    }
  }

  /**
   * @brief 检查全部三路电调是否在超时阈值内在线。
   */
  bool IsOnline(uint32_t timeout_ms = 0U) const
  {
    const uint32_t limit =
        (timeout_ms == 0U) ? param_.offline_timeout_ms : timeout_ms;
    const auto now = LibXR::Timebase::GetMicroseconds();
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
      if (!has_rx_[i])
      {
        return false;
      }
      if ((now - last_rx_time_[i]).ToMillisecond() > limit)
      {
        return false;
      }
    }
    return true;
  }

  /**
   * @brief 检查全部三路电调在线且状态码均为正常运转 (0xA5)。
   */
  bool IsRunning(uint32_t timeout_ms = 0U) const
  {
    if (!IsOnline(timeout_ms))
    {
      return false;
    }
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
      if (status_codes_[i] != STATUS_RUNNING)
      {
        return false;
      }
    }
    return true;
  }

  uint8_t GetStatusCode(uint8_t idx) const
  {
    return (idx < MOTOR_COUNT) ? status_codes_[idx] : 0U;
  }

  int16_t GetTargetRpm(uint8_t idx) const
  {
    return (idx < MOTOR_COUNT) ? target_rpm_[idx] : 0;
  }

  void OnMonitor() {}

 private:
  static int8_t ClampDir(int8_t d) { return (d >= 0) ? 1 : -1; }

  static void RxCallback(bool in_isr, G4FricMotor* self,
                         const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    if (pack.dlc < 1U || pack.id < self->param_.rx_id_base)
    {
      return;
    }
    const uint32_t idx = pack.id - self->param_.rx_id_base;
    if (idx < MOTOR_COUNT)
    {
      self->slots_[idx].frame.Store(
          TimedPack{pack, LibXR::Timebase::GetMicroseconds()});
    }
  }

  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack{};
    LibXR::MicrosecondTimestamp rx_us{};
  };

  LibXR::CAN* can_;
  Param param_;
  std::array<int8_t, MOTOR_COUNT> dirs_;
  std::array<int16_t, MOTOR_COUNT> target_rpm_{};
  std::array<uint8_t, MOTOR_COUNT> status_codes_{};
  std::array<bool, MOTOR_COUNT> has_rx_{};
  std::array<LibXR::MicrosecondTimestamp, MOTOR_COUNT> last_rx_time_{};
  struct RxSlot
  {
    LibXR::LatestSnapshot<TimedPack> frame{TimedPack{}};
  };

  std::array<RxSlot, MOTOR_COUNT> slots_{};
};
