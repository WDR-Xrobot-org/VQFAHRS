#include "VQFAHRS.hpp"

#ifdef VQF_TEST_SHARED_HEADERS
#include "AttitudeEkf/imu_types.hpp"
#include "ESKF/eskf_imu_types.hpp"
#endif

#include <cassert>
#include <chrono>
#include <limits>
#include <thread>

namespace
{
using Vec = Eigen::Matrix<float, 3, 1>;
using LibXR::Topic;
using wdr_imu::Attitude;
using wdr_imu::DmFusionDiagnostics;
using wdr_imu::DtSource;
using namespace std::chrono_literals;

constexpr float GRAVITY = 9.80665f;
constexpr float PI = 3.14159265358979323846f;

bool near(float actual, float expected, float tolerance = 1e-4f)
{
  return std::fabs(actual - expected) <= tolerance;
}

template <typename Data>
Data receive(Topic::ASyncSubscriber<Data>& subscriber)
{
  for (unsigned attempt = 0; attempt < 1000; ++attempt)
  {
    if (subscriber.Available())
    {
      auto result = subscriber.GetData();
      subscriber.StartWaiting();
      return result;
    }
    std::this_thread::sleep_for(100us);
  }
  assert(false && "topic receive timeout");
  return {};
}

struct Names
{
  const char* gyro;
  const char* accel;
  const char* attitude;
  const char* diagnostics;
  const char* command;
};

struct Fixture
{
  Fixture(LibXR::RamFS& ramfs, const Names& names, DtSource dt_source,
          float nominal_period = 0.001f, bool accl_in_g = false)
      : gyro(Topic::FindOrCreate<Vec>(names.gyro)),
        accel(Topic::FindOrCreate<Vec>(names.accel)),
        output(Topic::FindOrCreate<Attitude>(names.attitude)),
        diagnostics(Topic::FindOrCreate<DmFusionDiagnostics>(names.diagnostics)),
        filter(ramfs, {.gyro_topic_name = names.gyro,
                       .accl_topic_name = names.accel,
                       .quaternion_topic_name = "",
                       .euler_topic_name = "",
                       .accl_in_g = accl_in_g,
                       .tau_acc = 3.0f,
                       .task_stack_depth = 65536,
                       .command_name = names.command,
                       .dt_source = dt_source,
                       .nominal_period_s = nominal_period,
                       .output_topic_name = names.attitude,
                       .diagnostics_topic_name = names.diagnostics})
  {
    output.StartWaiting();
    diagnostics.StartWaiting();
  }

  Attitude Step(uint64_t stamp, Vec angular, Vec linear = Vec{0, 0, GRAVITY})
  {
    // 等待解算线程重新订阅。算法时间戳独立于 Linux 调度。
    std::this_thread::sleep_for(500us);
    accel.Publish(linear, LibXR::MicrosecondTimestamp(stamp));
    gyro.Publish(angular, LibXR::MicrosecondTimestamp(stamp));
    const auto result = receive(output);
    assert(result.time_us == stamp);
    return result;
  }

  Topic gyro, accel;
  Topic::ASyncSubscriber<Attitude> output;
  Topic::ASyncSubscriber<DmFusionDiagnostics> diagnostics;
  VQFAHRS filter;
};
}  // namespace

int main()
{
  LibXR::PlatformInit();
  static LibXR::RamFS ramfs;
  static Fixture fixed(ramfs, {"fixed_gyro", "fixed_acc", "fixed_out", "fixed_diag", "fixed"},
                       DtSource::FIXED);
  static Fixture measured(ramfs,
                          {"meas_gyro", "meas_acc", "meas_out", "meas_diag", "measured"},
                          DtSource::MEASURED);
  static Fixture tilted(ramfs, {"tilt_gyro", "tilt_acc", "tilt_out", "tilt_diag", "tilted"},
                        DtSource::FIXED, 0.002f, true);
  std::this_thread::sleep_for(50ms);

  Vec spin{0, 0, 20};
  const auto fixed_initial = fixed.Step(1000000, spin);
  const auto measured_initial = measured.Step(1000000, spin);
  assert(near(fixed_initial.yaw, 0.020f) && near(measured_initial.yaw, 0.020f));
  assert(fixed_initial.sequence == 1 && fixed_initial.converged && !fixed_initial.stable);
  assert(near(fixed_initial.gyro[2], 20.0f));
  assert(near(fixed_initial.quaternion[0], std::cos(0.010f)));
  assert(near(fixed_initial.quaternion[3], std::sin(0.010f)));
  assert(near(fixed_initial.roll, 0) && near(fixed_initial.pitch, 0));

  const auto fixed_diag = receive(fixed.diagnostics);
  const auto measured_diag = receive(measured.diagnostics);
  assert(fixed_diag.updates == 1 && fixed_diag.last_output_us == 1000000);
  assert(measured_diag.updates == 1 && measured_diag.last_input_us == 1000000);
  const auto fixed_next = fixed.Step(1020000, spin);
  const auto measured_next = measured.Step(1020000, spin);
  assert(near(fixed_next.yaw - fixed_initial.yaw, 0.020f));
  assert(near(measured_next.yaw - measured_initial.yaw, 0.060f));
  assert(receive(measured.diagnostics).dt_clamped == 1);
  const auto measured_short = measured.Step(1020025, spin);
  assert(near(measured_short.yaw - measured_next.yaw, 0.005f));
  assert(receive(measured.diagnostics).dt_clamped == 2);

  Attitude last{};
  uint64_t stamp = 1020000;
  for (unsigned i = 0; i < 180; ++i)
  {
    stamp += 1000;
    last = fixed.Step(stamp, spin);
  }
  assert(last.yaw < 0.0f && last.yaw_total > PI);
  assert(near(last.yaw_total, 3.64f, 0.002f) && last.sequence == 182);
  assert(near(last.motion_accel_b[2], 0.0f) && near(last.motion_accel_n[2], 0.0f));
  const auto accelerating = fixed.Step(stamp + 1000, spin, Vec{2, 0, GRAVITY});
  const auto& q = accelerating.quaternion;
  const Eigen::Quaternionf orientation(q[0], q[1], q[2], q[3]);
  const Vec nav = orientation * Vec{2, 0, GRAVITY} - Vec{0, 0, GRAVITY};
  const Vec body = orientation.conjugate() * nav;
  assert(accelerating.motion_accel_b[0] > 1.9f);
  for (unsigned i = 0; i < 3; ++i)
  {
    assert(near(accelerating.motion_accel_n[i], nav[i]));
    assert(near(accelerating.motion_accel_b[i], body[i]));
  }

  // 静止倾斜 30°，输入单位为 g，检查去重力和陀螺仪零偏估计。
  const Vec gravity_in_g{0, 0.5f, std::sqrt(0.75f)};
  const Vec static_bias{0.0f, 0.0f, 0.015f};
  Attitude rest{};
  for (unsigned i = 0; i < 1400; ++i)
  {
    rest = tilted.Step(2000000 + 2000 * i, static_bias, gravity_in_g);
  }
  assert(rest.stable && rest.converged);
  assert(std::fabs(rest.gyro[2]) < static_bias.z() * 0.5f);
  assert(near(rest.roll, PI / 6, 0.03f));
  assert(near(rest.accel[1], 0.5f * GRAVITY));
  for (unsigned i = 0; i < 3; ++i)
  {
    assert(std::fabs(rest.motion_accel_b[i]) < 0.3f);
    assert(std::fabs(rest.motion_accel_n[i]) < 0.3f);
  }

  std::this_thread::sleep_for(1ms);
  measured.gyro.Publish(spin, LibXR::MicrosecondTimestamp(1021025));
  assert(receive(measured.diagnostics).unpaired == 1);
  assert(!measured.output.Available());

  std::this_thread::sleep_for(1ms);
  const LibXR::MicrosecondTimestamp invalid_stamp(1022025);
  Vec level{0, 0, GRAVITY};
  Vec invalid_gyro{0, 0, std::numeric_limits<float>::quiet_NaN()};
  measured.accel.Publish(level, invalid_stamp);
  measured.gyro.Publish(invalid_gyro, invalid_stamp);
  const auto rejected = receive(measured.diagnostics);
  assert(rejected.rejected == 1 && rejected.last_output_us == 1020025);
  assert(!measured.output.Available());
}
