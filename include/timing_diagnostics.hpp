#ifndef FAST_LIO__TIMING_DIAGNOSTICS_HPP_
#define FAST_LIO__TIMING_DIAGNOSTICS_HPP_

#include <cstdint>
#include <limits>

namespace fast_lio
{

// 固定单线程回调使用的诊断索引, 不参与业务同步判断.
enum class TimingInput { Imu, Lidar };
enum class SyncWait { Unknown, NoLidar, NoImu, ImuBehind, Ready };

// 保留原始时刻和本窗口峰值; 无输入的峰值为NaN, 不伪造为新鲜零龄.
struct InputTiming
{
    std::uint64_t samples{0};  // 当前窗口实际回调次数.
    double last_source_sec{std::numeric_limits<double>::quiet_NaN()};
    double last_receive_ros_sec{std::numeric_limits<double>::quiet_NaN()};
    double last_source_step_sec{std::numeric_limits<double>::quiet_NaN()};
    double max_source_age_sec{std::numeric_limits<double>::quiet_NaN()};
    double max_gap_ms{0.0};  // 单调时钟回调入口间隔, 包含跨窗口空窗.
    double max_callback_ms{0.0};
};

// 只保存计数和最大值, 内存不随扫描数或运行时间增长.
struct TimingWindow
{
    InputTiming imu;
    InputTiming lidar;
    std::uint64_t ticks{0};
    std::uint64_t sync_ready{0};
    std::uint64_t no_lidar{0};
    std::uint64_t no_imu{0};
    std::uint64_t wait_imu{0};
    SyncWait last_sync{SyncWait::Unknown};
    double duration_sec{0.0};
    double max_timer_gap_ms{0.0};
    double max_timer_ms{0.0};
    double max_processing_ms{0.0};
    double max_world_publish_ms{0.0};  // 与既有计时点一致, 包含path发布.
    double max_body_publish_ms{0.0};
};

// 仅聚合调用方提供的标量, 不依赖ROS/传感器队列或返回控制决策.
class TimingDiagnostics
{
public:
    void observe_input(TimingInput input, double source_sec, double receive_ros_sec,
                       double receive_steady_sec, double callback_ms) noexcept;
    void observe_sync(SyncWait state) noexcept;
    void observe_processing(double processing_ms, double world_ms, double body_ms) noexcept;
    void begin_tick(double steady_sec) noexcept;
    // 只有单调时钟窗口满1s才允许日志; 不另建timer或线程.
    bool finish_tick(double started_steady_sec, double finished_steady_sec) noexcept;
    // 返回独立值快照并重置本窗统计, 保留跨窗的最后来源和间隔锚点.
    TimingWindow snapshot_and_reset(double steady_sec) noexcept;

private:
    TimingWindow window_;
    double window_start_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_tick_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_imu_receive_sec_{std::numeric_limits<double>::quiet_NaN()};
    double last_lidar_receive_sec_{std::numeric_limits<double>::quiet_NaN()};
};

// 返回稳定的日志字段值, 不依赖ROS枚举或可变字符串.
const char *sync_wait_name(SyncWait state) noexcept;

}  // namespace fast_lio

#endif  // FAST_LIO__TIMING_DIAGNOSTICS_HPP_
