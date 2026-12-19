# SPDX-License-Identifier: Apache-2.0

# Skywalker drivers — add subdirectories as drivers are created
add_subdirectory_ifdef(CONFIG_SKYWALKER_IMU imu)
add_subdirectory_ifdef(CONFIG_SKYWALKER_DRIVER_MOTOR motor)
add_subdirectory_ifdef(CONFIG_SKYWALKER_STATUS_LED led)
add_subdirectory_ifdef(CONFIG_SKYWALKER_STATUS_BUZZER buzzer)
add_subdirectory_ifdef(CONFIG_SKYWALKER_SIM_MUJOCO sim)
