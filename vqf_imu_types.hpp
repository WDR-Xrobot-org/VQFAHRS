#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace wdr_imu
{
// 相同载荷定义随各算法独立分发；同一翻译单元只声明一次，不屏蔽各算法自身类型。
#ifndef WDR_IMU_COMMON_TYPES_V1_HPP
#define WDR_IMU_COMMON_TYPES_V1_HPP
// 融合步长来源：FIXED 用名义周期（旧连续流 1 kHz），MEASURED 用相邻陀螺样本间隔。
enum class DtSource : uint8_t
{
  FIXED,
  MEASURED
};
// 融合侧诊断量，由输出姿态的模块发布；采集与传输诊断由采集模块各自发布。
struct DmFusionDiagnostics
{
  uint32_t updates{}, rejected{}, dt_clamped{}, drops{}, unpaired{};
  uint64_t last_input_us{}, last_output_us{};
  bool operator==(const DmFusionDiagnostics&) const = default;

  /**
   * @brief 除时间戳外的全部计数字段，用于判断诊断内容是否真的发生了变化。
   * @return 忽略 last_input_us/last_output_us 后的可比较快照。
   * @note 时间戳每拍都会推进，直接比较整个结构会让发布频率跟样本率挂钩。
   */
  DmFusionDiagnostics Publishable() const
  {
    auto copy = *this;
    copy.last_input_us = 0;
    copy.last_output_us = 0;
    return copy;
  }
};
// 步长限制在名义周期的 1/4 到 3 倍，越界取边界并由调用方计数。
inline constexpr float IMU_DT_MIN_RATIO = 0.25f;
inline constexpr float IMU_DT_MAX_RATIO = 3.0f;
// 诊断无变化时的心跳周期，单位 us。
inline constexpr uint64_t IMU_DIAGNOSTICS_PERIOD_US = uint64_t{1000} * 1000;
// 请求/上报的实测到达间隔限制在名义周期的 1/4 到 3 倍：重试、总线冲突和任务
// 延迟都会拉长间隔，异常步长不能原样灌进 EKF；越界时取边界。
inline float clamp_dt(float dt, float nominal_s, bool& clamped)
{
  clamped = false;
  const bool nominal_ok = std::isfinite(nominal_s) && nominal_s > 0;
  if (!std::isfinite(dt) || !nominal_ok)
  {
    clamped = true;
    return nominal_ok ? nominal_s : 0.0f;
  }
  const float low = nominal_s * IMU_DT_MIN_RATIO;
  const float high = nominal_s * IMU_DT_MAX_RATIO;
  if (dt < low)
  {
    clamped = true;
    return low;
  }
  if (dt > high)
  {
    clamped = true;
    return high;
  }
  return dt;
}
// 机体系轴向索引：右手系 x-roll、y-pitch、z-yaw。gyro/accel/motion_accel_b/n
// 等三分量数组与姿态角 roll/pitch/yaw 同序，统一按 roll,pitch,yaw 取用。
inline constexpr unsigned IMU_GYRO_INDEX_ROLL = 0;
inline constexpr unsigned IMU_GYRO_INDEX_PITCH = 1;
inline constexpr unsigned IMU_GYRO_INDEX_YAW = 2;

struct Sample
{
  float accel[3]{};    // m/s²，含重力；采集模块统一换算
  float gyro[3]{};     // rad/s
  uint64_t time_us{};  // 板载为采样时刻；DM 为完整帧或陀螺组的接收时刻
};
struct Attitude
{
  float quaternion[4]{1, 0, 0, 0};  // w,x,y,z
  // 姿态角统一按 roll,pitch,yaw 声明与发布，与下面的三分量数组同序，与 AttitudeEkf 一致。
  float roll{}, pitch{}, yaw{};     // rad
  float gyro[3]{}, accel[3]{};      // 已减零偏的角速度与已变换的加速度
  uint64_t time_us{};
  uint32_t sequence{};
  // 以下由 EKF 后处理给出。
  float yaw_total{};                               // rad，累计航向，不回绕
  float motion_accel_b[3]{}, motion_accel_n[3]{};  // m/s²，机体系/导航系
  bool stable{};                                   // 静止检测
  bool converged{};                                // EKF 已收敛
};
// 姿态角顺序是跨模块契约：成员声明顺序即 Topic 载荷布局，必须为 roll,pitch,yaw。
// 与 AttitudeEkf 的 imu_types.hpp 保持同名同布局，消费者按同一份载荷解析。
static_assert(offsetof(Attitude, roll) < offsetof(Attitude, pitch) &&
                  offsetof(Attitude, pitch) < offsetof(Attitude, yaw),
              "Attitude 姿态角必须按 roll,pitch,yaw 声明");
static_assert(IMU_GYRO_INDEX_ROLL == 0 && IMU_GYRO_INDEX_PITCH == 1 &&
                  IMU_GYRO_INDEX_YAW == 2,
              "三分量数组轴向索引必须为 roll,pitch,yaw");
// 拒绝非有限或零加速度样本：归一化会放大噪声，EKF 不应推进。
inline bool finite_sample(const Sample& s)
{
  float norm = 0;
  for (unsigned i = 0; i < 3; ++i)
  {
    if (!std::isfinite(s.accel[i]) || !std::isfinite(s.gyro[i]))
    {
      return false;
    }
    norm += s.accel[i] * s.accel[i];
  }
  return std::isfinite(norm) && norm > 1e-12f;
}
#endif  // WDR_IMU_COMMON_TYPES_V1_HPP
}  // namespace wdr_imu
