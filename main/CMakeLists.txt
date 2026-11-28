set(srcs
    "main.c"
    "sketch.cpp"
    "debug_log.cpp"
    "wifi_manager.cpp"
    "web_server.cpp"
    "controller_manager.cpp"
    "drive_manager.cpp"
    "display_manager.cpp"
    "motor_manager.cpp"
    "settings_manager.cpp"
    "imu.cpp"
    "arm_control.cpp"
    "self_right.cpp"
    "nose_down.cpp"
    "loop_stats.cpp"
    "robot_platform.cpp"
    "robot_control.cpp"
    "ble_link.cpp"
    "link_service.cpp"
    "ota_manager.cpp"
    "web_api.cpp"
    # Portable core (host-tested in tests/native)
    "core/robot_params.cpp"
    "core/robot_telemetry.cpp"
    "core/robot_msg_queue.cpp"
    "core/robot_arbiter.cpp"
    "core/robot_ota.cpp"
    "core/robot_link.cpp"
    "core/robot_util.cpp"
    "core/robot_input.cpp")

set(requires "bluepad32" "bluepad32_arduino" "arduino" "btstack" "esp_http_server" "driver" "esp_coex" "nvs_flash"
    "app_update" "esp_app_format" "esp_partition" "mbedtls")

idf_component_register(SRCS "${srcs}"
                    INCLUDE_DIRS "." "core" "../shared/jrs_protocol/include"
                    REQUIRES "${requires}")
