#include "timing_diagnostics.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

// 使用显式失败而不是assert, 确保Release/-DNDEBUG仍执行诊断回归.
int main()
{
    const auto expect = [](bool condition, const char *message) {
        if (!condition) throw std::runtime_error(message);
    };
    const auto near = [](double a, double b) { return std::abs(a - b) < 1e-7; };
    try {
        fast_lio::TimingDiagnostics diagnostics;
        diagnostics.begin_tick(10.0);
        expect(!diagnostics.finish_tick(10.0, 10.01), "窗口未满1s不得报告");
        diagnostics.observe_input(fast_lio::TimingInput::Imu, 100.0, 100.002, 10.02, 0.2);
        diagnostics.observe_input(fast_lio::TimingInput::Imu, 100.005, 101.405, 10.025, 350.0);
        diagnostics.observe_input(fast_lio::TimingInput::Imu, 100.010, 100.013, 10.03, 0.1);
        diagnostics.observe_input(fast_lio::TimingInput::Lidar, 99.9, 100.001, 10.04, 2.0);
        diagnostics.observe_sync(fast_lio::SyncWait::NoLidar);
        diagnostics.observe_sync(fast_lio::SyncWait::NoImu);
        diagnostics.observe_sync(fast_lio::SyncWait::ImuBehind);
        diagnostics.observe_sync(fast_lio::SyncWait::Ready);
        // 单个尖峰必须留在窗口最大值中, 不能被后续正常帧覆盖.
        diagnostics.observe_processing(180.0, 500.0, 200.0);
        diagnostics.observe_processing(18.0, 0.1, 1.0);
        diagnostics.begin_tick(11.0);
        expect(diagnostics.finish_tick(11.0, 11.02), "窗口满1s必须报告");
        auto window = diagnostics.snapshot_and_reset(11.02);
        expect(window.ticks == 2, "timer次数不符");
        expect(window.imu.samples == 3 && window.lidar.samples == 1, "输入次数不符");
        expect(near(window.imu.max_source_age_sec, 1.4), "丢失IMU源龄尖峰");
        expect(near(window.imu.max_callback_ms, 350.0), "丢失callback耗时尖峰");
        expect(near(window.imu.max_gap_ms, 5.0), "接收间隔统计错误");
        expect(near(window.imu.last_source_sec, 100.010), "最新原始源戳错误");
        expect(near(window.imu.last_source_step_sec, 0.005), "原始源戳增量错误");
        expect(near(window.max_timer_gap_ms, 1000.0), "timer调度间隔错误");
        expect(near(window.max_timer_ms, 20.0), "完整timer耗时错误");
        expect(near(window.max_processing_ms, 180.0), "丢失处理耗时尖峰");
        expect(near(window.max_world_publish_ms, 500.0), "丢失world/path发布尖峰");
        expect(near(window.max_body_publish_ms, 200.0), "丢失body发布尖峰");
        expect(window.sync_ready == 1 && window.no_lidar == 1 &&
               window.no_imu == 1 && window.wait_imu == 1, "同步状态计数错误");
        expect(window.last_sync == fast_lio::SyncWait::Ready, "最新同步状态错误");
        expect(near(window.duration_sec, 1.02), "窗口时长错误");

        diagnostics.begin_tick(11.03);
        diagnostics.observe_input(fast_lio::TimingInput::Imu, 99.0, 101.0, 11.04, 0.3);
        expect(!diagnostics.finish_tick(11.03, 11.04), "重置后不应立即报告");
        auto next = diagnostics.snapshot_and_reset(11.05);
        expect(next.imu.samples == 1 && next.lidar.samples == 0, "窗口计数未重置");
        expect(near(next.imu.max_source_age_sec, 2.0), "新窗口最大值错误");
        expect(near(next.imu.last_source_step_sec, -1.010), "回拨被诊断掩盖");
        expect(near(next.imu.max_gap_ms, 1010.0), "跨窗口输入空窗被丢弃");
        expect(near(next.max_timer_gap_ms, 30.0), "跨窗口timer间隔被丢弃");
        expect(next.max_processing_ms == 0.0 && next.sync_ready == 0, "窗口最大值未重置");
        expect(std::isnan(next.lidar.max_source_age_sec), "无输入窗口不能伪造源龄0");
        expect(near(next.lidar.last_source_sec, 99.9), "重置不应抹去最新来源证据");
        expect(std::string(fast_lio::sync_wait_name(fast_lio::SyncWait::ImuBehind)) ==
               "wait_imu", "同步等待名称错误");

        fast_lio::TimingDiagnostics missing;
        auto empty = missing.snapshot_and_reset(0.0);
        expect(std::isnan(empty.imu.last_source_sec), "从未收到IMU必须保留missing");
        expect(empty.imu.samples == 0 && empty.ticks == 0, "空窗口计数错误");
        std::cout << "timing_diagnostics: 全部回归通过\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
