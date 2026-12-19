#include "chassis_app.hpp"

#include <robotics/vehicle/active_vehicle.hpp>

int main() {
    static skywalker::app::ChassisApp app(skywalker::robotics::vehicle::activeCalibration());
    app.init();
    app.run();
}
