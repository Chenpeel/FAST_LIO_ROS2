#include "timing_diagnostics.hpp"

#include <algorithm>
#include <cmath>

namespace fast_lio
{

void TimingDiagnostics::observe_input(TimingInput input, double source_sec,
                                     double receive_ros_sec, double receive_steady_sec,
                                     double callback_ms) noexcept
{
    auto &value = input == TimingInput::Imu ? window_.imu : window_.lidar;
    auto &previous_receive = input == TimingInput::Imu ?
        last_imu_receive_sec_ : last_lidar_receive_sec_;
    const double age_sec = receive_ros_sec - source_sec;
    value.max_source_age_sec = value.samples == 0 ? age_sec :
        std::max(value.max_source_age_sec, age_sec);
    if (std::isfinite(previous_receive)) {
        value.max_gap_ms = std::max(value.max_gap_ms,
                                   (receive_steady_sec - previous_receive) * 1000.0);
    }
    value.last_source_step_sec = source_sec - value.last_source_sec;
    value.last_source_sec = source_sec;
    value.last_receive_ros_sec = receive_ros_sec;
    value.max_callback_ms = std::max(value.max_callback_ms, callback_ms);
    previous_receive = receive_steady_sec;
    ++value.samples;
}

void TimingDiagnostics::observe_sync(SyncWait state) noexcept
{
    window_.last_sync = state;
    switch (state) {
        case SyncWait::NoLidar: ++window_.no_lidar; break;
        case SyncWait::NoImu: ++window_.no_imu; break;
        case SyncWait::ImuBehind: ++window_.wait_imu; break;
        case SyncWait::Ready: ++window_.sync_ready; break;
        case SyncWait::Unknown: break;
    }
}

void TimingDiagnostics::observe_processing(double processing_ms,
                                          double world_ms, double body_ms) noexcept
{
    window_.max_processing_ms = std::max(window_.max_processing_ms, processing_ms);
    window_.max_world_publish_ms = std::max(window_.max_world_publish_ms, world_ms);
    window_.max_body_publish_ms = std::max(window_.max_body_publish_ms, body_ms);
}

void TimingDiagnostics::begin_tick(double steady_sec) noexcept
{
    if (!std::isfinite(window_start_sec_)) window_start_sec_ = steady_sec;
    if (std::isfinite(last_tick_sec_)) {
        window_.max_timer_gap_ms = std::max(window_.max_timer_gap_ms,
                                          (steady_sec - last_tick_sec_) * 1000.0);
    }
    last_tick_sec_ = steady_sec;
    ++window_.ticks;
}

bool TimingDiagnostics::finish_tick(double started_steady_sec,
                                   double finished_steady_sec) noexcept
{
    window_.max_timer_ms = std::max(window_.max_timer_ms,
                                  (finished_steady_sec - started_steady_sec) * 1000.0);
    return std::isfinite(window_start_sec_) && finished_steady_sec - window_start_sec_ >= 1.0;
}

TimingWindow TimingDiagnostics::snapshot_and_reset(double steady_sec) noexcept
{
    window_.duration_sec = std::isfinite(window_start_sec_) ?
        steady_sec - window_start_sec_ : 0.0;
    const TimingWindow result = window_;
    window_ = TimingWindow{};
    // 只保留真实来源和入口时钟锚点, 不续源龄、计数或最大值.
    window_.imu.last_source_sec = result.imu.last_source_sec;
    window_.imu.last_receive_ros_sec = result.imu.last_receive_ros_sec;
    window_.lidar.last_source_sec = result.lidar.last_source_sec;
    window_.lidar.last_receive_ros_sec = result.lidar.last_receive_ros_sec;
    window_start_sec_ = steady_sec;
    return result;
}

const char *sync_wait_name(SyncWait state) noexcept
{
    switch (state) {
        case SyncWait::NoLidar: return "no_lidar";
        case SyncWait::NoImu: return "no_imu";
        case SyncWait::ImuBehind: return "wait_imu";
        case SyncWait::Ready: return "ready";
        case SyncWait::Unknown: return "unknown";
    }
    return "unknown";
}

}  // namespace fast_lio
