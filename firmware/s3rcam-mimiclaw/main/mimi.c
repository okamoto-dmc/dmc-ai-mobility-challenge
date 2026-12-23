#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_spiffs.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "tools/tool_tof.h"
#include "vision/course_preview.h"

#include "mimi_config.h"
#include "bus/message_bus.h"
#include "wifi/wifi_manager.h"
#include "channels/telegram/telegram_bot.h"
#include "channels/feishu/feishu_bot.h"
#include "llm/llm_proxy.h"
#include "agent/agent_loop.h"
#include "memory/memory_store.h"
#include "memory/session_mgr.h"
#include "gateway/ws_server.h"
#include "cli/serial_cli.h"
#include "proxy/http_proxy.h"
#include "tools/tool_registry.h"
#include "tools/tool_robot.h"
#include "cron/cron_service.h"
#include "heartbeat/heartbeat.h"
#include "skills/skill_loader.h"
#include "onboard/wifi_onboard.h"
#include "camera/camera_driver.h"
#include "telemetry.h"
#include "dashboard_server.h"
#include "cam_stream_server.h"
#include "rc_server.h"
#include "setup_check.h"
#include "sensors/imu_mpu6886.h"

static const char *TAG = "mimi";

static esp_err_t init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition truncated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

/* ── 電源を素早く3回入れ直したら、初期設定ページを開く ──────────
 * Telegramのトークンを間違えたときなど、Telegramから直せない場合の入口。
 * 起動のたびに回数を1つ増やして保存し、QUICK_BOOT_MS 動き続けたら0に戻す。 */
#define QUICK_BOOT_MS   8000
#define QUICK_BOOT_NS   "boot_cfg"
#define QUICK_BOOT_KEY  "quick"

static void quick_boot_save(uint8_t n)
{
    nvs_handle_t nvs;
    if (nvs_open(QUICK_BOOT_NS, NVS_READWRITE, &nvs) != ESP_OK) return;
    nvs_set_u8(nvs, QUICK_BOOT_KEY, n);
    nvs_commit(nvs);
    nvs_close(nvs);
}

static void quick_boot_clear_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(QUICK_BOOT_MS));
    quick_boot_save(0);
    vTaskDelete(NULL);
}

static bool quick_boot_wants_setup(void)
{
    uint8_t prev = 0, next = 0;
    nvs_handle_t nvs;
    if (nvs_open(QUICK_BOOT_NS, NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_u8(nvs, QUICK_BOOT_KEY, &prev);
        nvs_close(nvs);
    }
    bool open_setup = setup_quick_boot(prev, esp_reset_reason() == ESP_RST_POWERON, &next);
    if (next != prev) quick_boot_save(next);

    if (next != 0 &&
        xTaskCreate(quick_boot_clear_task, "quick_boot", 4096, NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
        quick_boot_save(0);   /* 数え続けて勝手に設定ページへ入らないようにする */
    }
    return open_setup;
}

static esp_err_t init_spiffs(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = MIMI_SPIFFS_BASE,
        .partition_label = NULL,
        .max_files = 10,
        .format_if_mount_failed = true,
    };

    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(ret));
        return ret;
    }

    size_t total = 0, used = 0;
    esp_spiffs_info(NULL, &total, &used);
    ESP_LOGI(TAG, "SPIFFS: total=%d, used=%d", (int)total, (int)used);

    return ESP_OK;
}

/* Outbound dispatch task: reads from outbound queue and routes to channels */
static void outbound_dispatch_task(void *arg)
{
    ESP_LOGI(TAG, "Outbound dispatch started");

    while (1) {
        mimi_msg_t msg;
        if (message_bus_pop_outbound(&msg, UINT32_MAX) != ESP_OK) continue;

        ESP_LOGI(TAG, "Dispatching response to %s:%s", msg.channel, msg.chat_id);

        if (strcmp(msg.channel, MIMI_CHAN_TELEGRAM) == 0) {
            esp_err_t send_err = telegram_send_message(msg.chat_id, msg.content);
            if (send_err != ESP_OK) {
                ESP_LOGE(TAG, "Telegram send failed for %s: %s", msg.chat_id, esp_err_to_name(send_err));
            } else {
                ESP_LOGI(TAG, "Telegram send success for %s (%d bytes)", msg.chat_id, (int)strlen(msg.content));
            }
        } else if (strcmp(msg.channel, MIMI_CHAN_FEISHU) == 0) {
            esp_err_t send_err = feishu_send_message(msg.chat_id, msg.content);
            if (send_err != ESP_OK) {
                ESP_LOGE(TAG, "Feishu send failed for %s: %s", msg.chat_id, esp_err_to_name(send_err));
            } else {
                ESP_LOGI(TAG, "Feishu send success for %s (%d bytes)", msg.chat_id, (int)strlen(msg.content));
            }
        } else if (strcmp(msg.channel, MIMI_CHAN_WEBSOCKET) == 0) {
            esp_err_t ws_err = ws_server_send(msg.chat_id, msg.content);
            if (ws_err != ESP_OK) {
                ESP_LOGW(TAG, "WS send failed for %s: %s", msg.chat_id, esp_err_to_name(ws_err));
            }
        } else if (strcmp(msg.channel, MIMI_CHAN_SYSTEM) == 0) {
            ESP_LOGI(TAG, "System message [%s]: %.128s", msg.chat_id, msg.content);
        } else {
            ESP_LOGW(TAG, "Unknown channel: %s", msg.channel);
        }

        free(msg.content);
    }
}

void app_main(void)
{
    /* Silence noisy components */
    esp_log_level_set("esp-x509-crt-bundle", ESP_LOG_WARN);

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  MimiClaw - ESP32-S3 AI Agent");
    ESP_LOGI(TAG, "========================================");

    /* Print memory info */
    ESP_LOGI(TAG, "Internal free: %d bytes",
             (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    ESP_LOGI(TAG, "PSRAM free:    %d bytes",
             (int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    /* Phase 1: Core infrastructure */
    ESP_ERROR_CHECK(init_nvs());
    const bool force_setup = quick_boot_wants_setup();
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(init_spiffs());

    /* Initialize subsystems */
    ESP_ERROR_CHECK(message_bus_init());
    ESP_ERROR_CHECK(memory_store_init());
    ESP_ERROR_CHECK(skill_loader_init());
    ESP_ERROR_CHECK(session_mgr_init());
    ESP_ERROR_CHECK(wifi_manager_init());
    ESP_ERROR_CHECK(http_proxy_init());
    ESP_ERROR_CHECK(telegram_bot_init());
    ESP_ERROR_CHECK(feishu_bot_init());
    ESP_ERROR_CHECK(llm_proxy_init());
    ESP_ERROR_CHECK(tool_registry_init());

    /* Initialize on-board camera (GC0308). Non-fatal: if the module is
     * missing or wiring is wrong, scan_area will retry on first use.
     * 起動時は「存在確認」のみ。UXGA+JPEGはフリーランニングDMA負荷が大きく、
     * このままWiFi接続まで放置するとEOF-OVFが発生し続けてネットワークスタックの
     * 応答性を悪化させる(ダッシュボード ERR_ADDRESS_UNREACHABLE の原因と推定)ため、
     * 確認後は明示的に停止し、scan_area/dashboardの実使用時のみ再初期化させる。 */
    {
        esp_err_t cam_err = camera_driver_init();
        if (cam_err != ESP_OK) {
            ESP_LOGW(TAG, "Camera init failed at boot (0x%x). scan_area will retry lazily.",
                     (unsigned)cam_err);
        } else {
            camera_driver_deinit();  /* WiFi接続前にフリーランニングを止める */
        }
    }

    /* Telemetry struct + mutex — must be called before any telemetry_set_*() */
    telemetry_init();

    tool_tof_start_polling_task();           // ← 追加: ToF 200msポーリング開始
    course_preview_start();                  // カメラ先読み速度調整タスク(デフォルト無効)

    /* IMU (BMI270) — 初期化。非致命的。
     * Port A (G1/G2) は ATOM Lite Bridge 用 UART として使用されているため、
     * I2C_NUM_0 (GPIO38/39) の共有バス経由は試みず soft-I2C (SDA=GPIO45/SCL=GPIO0) で
     * 直接初期化する。 */
    {
        esp_err_t imu_err = imu_mpu6886_init();
        if (imu_err != ESP_OK) {
            ESP_LOGW(TAG, "IMU init failed (%s), dashboard will show 'not found'",
                     esp_err_to_name(imu_err));
        }
    }

    ESP_ERROR_CHECK(cron_service_init());
    ESP_ERROR_CHECK(heartbeat_init());
    ESP_ERROR_CHECK(agent_loop_init());

    /* Start Serial CLI first (works without WiFi) */
    ESP_ERROR_CHECK(serial_cli_init());

    /* Start WiFi */
    esp_err_t wifi_err = ESP_ERR_NOT_FOUND;
    if (force_setup) {
        ESP_LOGW(TAG, "電源が素早く%d回入れ直された → 初期設定ページを開く", SETUP_QUICK_BOOTS);
    } else {
        wifi_err = wifi_manager_start();
    }
    bool wifi_ok = false;
    if (wifi_err == ESP_OK) {
        ESP_LOGI(TAG, "Scanning nearby APs on boot...");
        wifi_manager_scan_and_print();
        ESP_LOGI(TAG, "Waiting for WiFi connection...");
        if (wifi_manager_wait_connected(30000) == ESP_OK) {
            wifi_ok = true;
            ESP_LOGI(TAG, "WiFi connected: %s", wifi_manager_get_ip());
        } else {
            ESP_LOGW(TAG, "WiFi connection timeout");
        }
    } else {
        ESP_LOGW(TAG, "No WiFi credentials configured");
    }

    if (!wifi_ok) {
        ESP_LOGW(TAG, "Entering WiFi onboarding mode...");
        wifi_onboard_start(WIFI_ONBOARD_MODE_CAPTIVE);  /* blocks, restarts on success */
        return;  /* unreachable */
    }

   // if (wifi_onboard_start(WIFI_ONBOARD_MODE_ADMIN) != ESP_OK) {
   //     ESP_LOGW(TAG, "Local admin portal unavailable; continuing without config hotspot");
   // }

    {
        /* Outbound dispatch task should start first to avoid dropping early replies. */
        ESP_ERROR_CHECK((xTaskCreatePinnedToCore(
            outbound_dispatch_task, "outbound",
            MIMI_OUTBOUND_STACK, NULL,
            MIMI_OUTBOUND_PRIO, NULL, MIMI_OUTBOUND_CORE) == pdPASS)
            ? ESP_OK : ESP_FAIL);

        /* Start network-dependent services */
        ESP_ERROR_CHECK(agent_loop_start());
        ESP_ERROR_CHECK(telegram_bot_start());
        ESP_ERROR_CHECK(feishu_bot_start());
        cron_service_start();
        heartbeat_start();
        ESP_ERROR_CHECK(ws_server_start());

        /* Dashboard: port 80 (HTML + WebSocket) and port 81 (MJPEG stream) */
        /* 非致命的: ダッシュボードが起動できなくてもロボットは動作継続 */
        {
            esp_err_t dash_err = dashboard_server_start();
            if (dash_err != ESP_OK) {
                ESP_LOGW(TAG, "Dashboard server failed to start (%s), continuing without it",
                         esp_err_to_name(dash_err));
            }
            esp_err_t cam_err = cam_stream_server_start();
            if (cam_err != ESP_OK) {
                ESP_LOGW(TAG, "Cam stream server failed to start (%s), continuing without it",
                         esp_err_to_name(cam_err));
            }
            /* スマホRCアプリ用HTTPS(443)。傾き操作に必須。失敗してもHTTP版RC(/rc)は使える */
            esp_err_t rc_err = rc_https_start();
            if (rc_err != ESP_OK) {
                ESP_LOGW(TAG, "RC HTTPS server failed to start (%s), continuing without it",
                         esp_err_to_name(rc_err));
            }
        }

        ESP_LOGI(TAG, "All services started!");
    }

    ESP_LOGI(TAG, "MimiClaw ready. Type 'help' for CLI commands.");
}
