#pragma once

#include <robotics/command/rc_control_adapter.hpp>

namespace skywalker::samples::control {

using robotics::RcMode;
using robotics::RcControlState;
using robotics::RcControlAdapter;

#if defined(CONFIG_SKYWALKER_REMOTE_RECEIVER)
inline communication::RemoteReceiver::Config receiverConfig() {
    return robotics::defaultRemoteReceiverConfig();
}
#endif

} // namespace skywalker::samples::control
