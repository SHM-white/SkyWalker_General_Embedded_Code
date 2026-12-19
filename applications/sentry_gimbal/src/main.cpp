#include "gimbal_app.hpp"

#include <robotics/vehicle/active_vehicle.hpp>

int main() {
    static skywalker::app::GimbalApp app(skywalker::robotics::vehicle::activeCalibration());
    app.init();
    app.run();
}
