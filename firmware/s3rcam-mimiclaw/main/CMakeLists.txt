idf_component_register(
    SRCS
        "mimi.c"
        "bus/message_bus.c"
        "wifi/wifi_manager.c"
        "channels/telegram/telegram_bot.c"
        "channels/telegram/telegram_owner.c"
        "channels/feishu/feishu_bot.c"
        "llm/llm_proxy.c"
        "agent/agent_loop.c"
        "agent/context_builder.c"
        "memory/memory_store.c"
        "memory/session_mgr.c"
        "gateway/ws_server.c"
        "cli/serial_cli.c"
        "proxy/http_proxy.c"
        "cron/cron_service.c"
        "heartbeat/heartbeat.c"
        "tools/tool_registry.c"
        "tools/tool_cron.c"
        "tools/tool_web_search.c"
        "tools/tool_get_time.c"
        "tools/tool_files.c"
        "tools/tool_gpio.c"
        "tools/tool_robot.c"
        "tools/tool_camera.c"
        "tools/gpio_policy.c"
        "sensors/imu_mpu6886.c"
        "camera/camera_driver.c"
        "skills/skill_loader.c"
        "onboard/wifi_onboard.c"
        "web/telemetry.c"
        "web/dashboard_server.c"
        "web/cam_stream_server.c"
        "tools/tool_tof.c"
        "tools/tool_speak.c"
        "tools/tool_sensors.c"
        "vision/course_preview.c"
    INCLUDE_DIRS
        "."
        "web"
    REQUIRES
        nvs_flash esp_wifi esp_netif esp_http_client esp_http_server
        esp_https_ota esp_event json spiffs console vfs app_update esp-tls
        esp_timer esp_websocket_client esp_driver_gpio esp_driver_i2c
        espressif__esp32-camera espressif__esp_jpeg
)
