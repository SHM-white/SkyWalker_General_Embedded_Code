#pragma once
#include <variant>
#include <cerrno>
#include <robotics/command/command_inputs.hpp>

namespace skywalker::robotics {
enum class SourceRole : std::uint8_t { Operator, Aim, Navigation };
using SourceValue = std::variant<RemoteState, core::Measurement<communication::vision::AimCommand>,
                                 communication::navigation::Command>;
struct SourceDiagnostics {
    int error = 0, sample_error = 0;
    std::uint32_t state = 0, dropped = 0;
    bool dropped_available = false;
};
struct SourceSample {
    SourceValue value{};
    communication::navigation::CruiseMeasurement navigation_cruise{};
    SourceDiagnostics diagnostics{};
};
// Static lifetime: sources/receivers must outlive the manager, even on errors.
// Startup thread calls start once; only the manager worker calls sample.
class ICommandSource {
public:
    virtual ~ICommandSource() = default;
    virtual SourceRole role() const = 0; // Fixed for this object's lifetime.
    virtual int start() = 0;             // 0 schedules reception, not necessarily online.
    // Bounded, preserve original timestamps. 0 writes a complete sample (which
    // may be offline/invalid); -EAGAIN retains cache; other errors invalidate it.
    virtual int sample(SourceSample &out) = 0;
    // Optional full-frame queue; only the manager worker consumes it. Diagnostic
    // snapshot readers never remove frames. -ENOTSUP means snapshot-only source.
    virtual int nextOperatorFrame(RemoteState &) {
        return -ENOTSUP;
    }
};
// Permission is a constraint, not a competing motion source.
class IPermissionSource {
public:
    virtual ~IPermissionSource() = default;
    virtual int start() = 0;
    // Same sample/cache contract; now_ms is local monotonic time.
    virtual int sample(std::uint64_t now_ms, RefereeState &out, SourceDiagnostics &diagnostics) = 0;
};
struct CommandSnapshot {
    CommandInputs observed{};
    CommandDecision decision{};
    SourceDiagnostics remote{}, vision{}, navigation{}, permission{};
};
// Preserve the selected producer stamp rather than arbitration/poll time.
inline core::Stamp sourceStamp(const CommandSnapshot &frame, ControlSource source) {
    if (source == ControlSource::Remote || source == ControlSource::KeyboardMouse) {
        const auto &s = frame.observed.remote.stamp;
        return {s.timestamp_ms * 1000, s.sequence, s.valid && frame.observed.remote.online};
    }
    if (source == ControlSource::Vision)
        return frame.decision.selected_vision.stamp;
    if (source == ControlSource::Autonomous)
        return frame.observed.navigation.stamp;
    // 本地生成的扫描/自主 Hold 使用自己的生产时间，不能借用导航或仲裁时刻，
    // 也不能让过期导航看起来仍然新鲜。
    if (source == ControlSource::LocalBehavior)
        return frame.decision.local_gimbal_stamp;
    return {};
}
}
