/* IMU driver — BMI270 6-axis IMU (ATOM S3R-CAM built-in)
 * Soft I2C: SDA=GPIO45, SCL=GPIO0, addr=0x68
 * BMM150 is accessed via BMI270 secondary interface (not directly).
 *
 * Function names remain "mpu6886" for API compatibility with the rest of
 * the codebase (dashboard, telemetry, etc.).
 */

#include "sensors/imu_mpu6886.h"
#include "sensors/bmi270_config.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "bmi270";

/* ---- BMI270 レジスタ定義 -------------------------------------------------- */

#define BMI270_ADDR         0x68   /* SDO = GND */

#define REG_CHIP_ID         0x00   /* expects 0x24 */
#define REG_STATUS          0x03
#define REG_ACC_DATA_X_LSB  0x0C   /* 12 bytes: acc xyz + gyr xyz (LSB first) */
#define REG_GYR_DATA_X_LSB  0x12
#define REG_SENSORTIME_0    0x18
#define REG_INT_STATUS_0    0x1C
#define REG_INT_STATUS_1    0x1D
#define REG_INTERNAL_STATUS 0x21   /* bit[3:0]=0x01 → init ok */
#define REG_TEMPERATURE_0   0x22
#define REG_ACC_CONF        0x40   /* output data rate & filter */
#define REG_ACC_RANGE       0x41
#define REG_GYR_CONF        0x42
#define REG_GYR_RANGE       0x43
#define REG_PWR_CONF        0x7C
#define REG_PWR_CTRL        0x7D
#define REG_CMD             0x7E
#define REG_INIT_CTRL       0x59
#define REG_INIT_DATA       0x5E   /* burst-write config file here */
#define REG_INIT_ADDR_0     0x5B
#define REG_INIT_ADDR_1     0x5C

#define BMI270_CHIP_ID      0x24

/* ±2g in 16-bit → 1/16384 g/LSB */
#define ACCEL_SCALE  (2.0f / 32768.0f)
/* ±2000 dps in 16-bit → 1/16.384 dps/LSB */
#define GYRO_SCALE   (2000.0f / 32768.0f)

/* ---- 状態 ----------------------------------------------------------------- */

typedef enum {
    IMU_MODE_NONE = 0,
    IMU_MODE_HW_I2C,
    IMU_MODE_SOFT_I2C,
} imu_mode_t;

static imu_mode_t              s_mode  = IMU_MODE_NONE;
static bool                    s_ready = false;
static i2c_master_dev_handle_t s_dev   = NULL;

/* ---- ハードウェア I2C (共有バス) ------------------------------------------ */

static esp_err_t hw_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, 2, 200);
}

static esp_err_t hw_read_regs(uint8_t reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, dst, len, 200);
}

/* ---- ソフトウェア I2C (bit-bang) ------------------------------------------
 * ATOM S3R-CAM 内蔵 BMI270: SDA=GPIO45, SCL=GPIO0
 * open-drain + 内部プルアップ, 100kHz 相当 (half-period = 5µs)
 * ------------------------------------------------------------------------- */

#define SOFT_SDA    45
#define SOFT_SCL     0
#define SOFT_HUS     5   /* half-period [µs] → ~100 kHz */

static inline void sda_hi(void) { gpio_set_level(SOFT_SDA, 1); }
static inline void sda_lo(void) { gpio_set_level(SOFT_SDA, 0); }
static inline void scl_hi(void) { gpio_set_level(SOFT_SCL, 1); }
static inline void scl_lo(void) { gpio_set_level(SOFT_SCL, 0); }
static inline int  sda_rd(void) { return gpio_get_level(SOFT_SDA); }
static inline void dly(void)    { esp_rom_delay_us(SOFT_HUS); }

static void si2c_gpio_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask   = (1ULL << SOFT_SDA) | (1ULL << SOFT_SCL),
        .mode           = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en     = GPIO_PULLUP_ENABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    sda_hi(); scl_hi();
    dly(); dly();
}

static void si2c_start(void)
{
    sda_hi(); dly(); scl_hi(); dly();
    sda_lo(); dly();
    scl_lo(); dly();
}

static void si2c_stop(void)
{
    sda_lo(); dly();
    scl_hi(); dly();
    sda_hi(); dly();
}

static bool si2c_write_byte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if (b & (1 << i)) sda_hi(); else sda_lo();
        dly(); scl_hi(); dly(); scl_lo();
    }
    sda_hi(); dly(); scl_hi(); dly();
    bool ack = (sda_rd() == 0);
    scl_lo(); dly();
    return ack;
}

static uint8_t si2c_read_byte(bool send_ack)
{
    uint8_t v = 0;
    sda_hi();
    for (int i = 7; i >= 0; i--) {
        dly(); scl_hi(); dly();
        if (sda_rd()) v |= (1 << i);
        scl_lo();
    }
    if (send_ack) sda_lo(); else sda_hi();
    dly(); scl_hi(); dly(); scl_lo();
    sda_hi(); dly();
    return v;
}

static esp_err_t si2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len)
{
    si2c_start();
    if (!si2c_write_byte((addr << 1) | 0)) { si2c_stop(); return ESP_FAIL; }
    if (!si2c_write_byte(reg))             { si2c_stop(); return ESP_FAIL; }
    si2c_start();
    if (!si2c_write_byte((addr << 1) | 1)) { si2c_stop(); return ESP_FAIL; }
    for (size_t i = 0; i < len; i++) {
        dst[i] = si2c_read_byte(i < len - 1);
    }
    si2c_stop();
    return ESP_OK;
}

static esp_err_t si2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    si2c_start();
    if (!si2c_write_byte((addr << 1) | 0)) { si2c_stop(); return ESP_FAIL; }
    if (!si2c_write_byte(reg))             { si2c_stop(); return ESP_FAIL; }
    if (!si2c_write_byte(val))             { si2c_stop(); return ESP_FAIL; }
    si2c_stop();
    return ESP_OK;
}

/* バースト書き込み（設定ファイルロード用）*/
static esp_err_t si2c_burst_write(uint8_t addr, uint8_t reg,
                                   const uint8_t *data, size_t len)
{
    si2c_start();
    if (!si2c_write_byte((addr << 1) | 0)) { si2c_stop(); return ESP_FAIL; }
    if (!si2c_write_byte(reg))             { si2c_stop(); return ESP_FAIL; }
    for (size_t i = 0; i < len; i++) {
        if (!si2c_write_byte(data[i])) { si2c_stop(); return ESP_FAIL; }
    }
    si2c_stop();
    return ESP_OK;
}

/* ソフトウェア I2C バス全スキャン */
static void si2c_scan_bus(void)
{
    ESP_LOGI(TAG, "Scanning soft-I2C bus (SDA=GPIO%d SCL=GPIO%d)...", SOFT_SDA, SOFT_SCL);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        si2c_start();
        bool ack = si2c_write_byte((addr << 1) | 0);
        si2c_stop();
        if (ack) {
            ESP_LOGI(TAG, "  device found at 0x%02x", addr);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "  no devices found on GPIO%d/GPIO%d", SOFT_SDA, SOFT_SCL);
    } else {
        ESP_LOGI(TAG, "  %d device(s) found", found);
    }
}

/* ---- BMI270 設定ファイルロード -------------------------------------------- */

/* 設定ファイルを 256バイトずつバースト書き込みする */
static esp_err_t bmi270_load_config(void)
{
    /* 設定ロード開始 */
    if (s_mode == IMU_MODE_HW_I2C) {
        hw_write_reg(REG_PWR_CONF,  0x00);  /* adv_power_save = OFF */
        vTaskDelay(pdMS_TO_TICKS(1));
        hw_write_reg(REG_INIT_CTRL, 0x00);  /* 設定ロード準備 */
    } else {
        si2c_write_reg(BMI270_ADDR, REG_PWR_CONF,  0x00);
        vTaskDelay(pdMS_TO_TICKS(1));
        si2c_write_reg(BMI270_ADDR, REG_INIT_CTRL, 0x00);
    }
    vTaskDelay(pdMS_TO_TICKS(1));

    const size_t total = BMI270_CONFIG_SIZE;
    const size_t chunk = 256;

    for (size_t offset = 0; offset < total; offset += chunk) {
        /* アドレスポインタを設定（バイト単位でなくワード単位）*/
        uint16_t word_addr = (uint16_t)(offset / 2);
        uint8_t addr_lo = (uint8_t)(word_addr & 0x0F);
        uint8_t addr_hi = (uint8_t)((word_addr >> 4) & 0xFF);

        size_t sz = (offset + chunk <= total) ? chunk : (total - offset);

        if (s_mode == IMU_MODE_HW_I2C) {
            uint8_t ab[2] = { REG_INIT_ADDR_0, addr_lo };
            i2c_master_transmit(s_dev, ab, 2, 200);
            uint8_t ab2[2] = { REG_INIT_ADDR_1, addr_hi };
            i2c_master_transmit(s_dev, ab2, 2, 200);

            /* データ書き込み: REG_INIT_DATA + chunk bytes */
            uint8_t *buf = malloc(sz + 1);
            if (!buf) return ESP_ERR_NO_MEM;
            buf[0] = REG_INIT_DATA;
            memcpy(buf + 1, bmi270_config_file + offset, sz);
            i2c_master_transmit(s_dev, buf, sz + 1, 500);
            free(buf);
        } else {
            si2c_write_reg(BMI270_ADDR, REG_INIT_ADDR_0, addr_lo);
            si2c_write_reg(BMI270_ADDR, REG_INIT_ADDR_1, addr_hi);
            si2c_burst_write(BMI270_ADDR, REG_INIT_DATA,
                             bmi270_config_file + offset, sz);
        }
    }

    /* 設定ロード完了 */
    if (s_mode == IMU_MODE_HW_I2C) {
        hw_write_reg(REG_INIT_CTRL, 0x01);
    } else {
        si2c_write_reg(BMI270_ADDR, REG_INIT_CTRL, 0x01);
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 初期化確認 */
    uint8_t status = 0;
    if (s_mode == IMU_MODE_HW_I2C) {
        hw_read_regs(REG_INTERNAL_STATUS, &status, 1);
    } else {
        si2c_read_regs(BMI270_ADDR, REG_INTERNAL_STATUS, &status, 1);
    }
    if ((status & 0x0F) != 0x01) {
        ESP_LOGE(TAG, "BMI270 init failed: INTERNAL_STATUS=0x%02x (expect 0x01)", status);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BMI270 config loaded OK (INTERNAL_STATUS=0x%02x)", status);
    return ESP_OK;
}

/* ---- BMI270 センサー設定 --------------------------------------------------- */

static esp_err_t bmi270_configure_sensors(void)
{
    esp_err_t ret = ESP_OK;

    /* ACC: ±2g, ODR=100Hz, normal mode */
    /* GYR: ±2000dps, ODR=200Hz, normal mode */
    /* PWR_CTRL: temp + gyr + acc enabled */
    if (s_mode == IMU_MODE_HW_I2C) {
        ret |= hw_write_reg(REG_ACC_CONF,  0xA8);  /* ODR=100Hz, BW=normal, perf=cont */
        ret |= hw_write_reg(REG_ACC_RANGE, 0x00);  /* ±2g */
        ret |= hw_write_reg(REG_GYR_CONF,  0xA9);  /* ODR=200Hz, BW=normal, perf=cont */
        ret |= hw_write_reg(REG_GYR_RANGE, 0x00);  /* ±2000 dps */
        vTaskDelay(pdMS_TO_TICKS(1));
        ret |= hw_write_reg(REG_PWR_CTRL,  0x0E);  /* acc + gyr + temp */
        ret |= hw_write_reg(REG_PWR_CONF,  0x02);  /* fifo_self_wakeup = 1 */
    } else {
        si2c_write_reg(BMI270_ADDR, REG_ACC_CONF,  0xA8);
        si2c_write_reg(BMI270_ADDR, REG_ACC_RANGE, 0x00);
        si2c_write_reg(BMI270_ADDR, REG_GYR_CONF,  0xA9);
        si2c_write_reg(BMI270_ADDR, REG_GYR_RANGE, 0x00);
        vTaskDelay(pdMS_TO_TICKS(1));
        si2c_write_reg(BMI270_ADDR, REG_PWR_CTRL,  0x0E);
        si2c_write_reg(BMI270_ADDR, REG_PWR_CONF,  0x02);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return ret;
}

/* ---- 公開 API ------------------------------------------------------------- */

esp_err_t imu_mpu6886_init_with_bus(i2c_master_bus_handle_t bus)
{
    if (s_ready) return ESP_OK;
    if (!bus)    return ESP_ERR_INVALID_ARG;

    esp_err_t probe = i2c_master_probe(bus, BMI270_ADDR, 100);
    if (probe != ESP_OK) {
        ESP_LOGW(TAG, "BMI270 (0x%02x) not found on shared hw-I2C bus: %s",
                 BMI270_ADDR, esp_err_to_name(probe));
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "BMI270 found on shared hw-I2C bus at 0x%02x", BMI270_ADDR);

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BMI270_ADDR,
        .scl_speed_hz    = 400000,
    };
    if (i2c_master_bus_add_device(bus, &dev_cfg, &s_dev) != ESP_OK) {
        return ESP_FAIL;
    }

    uint8_t chip_id = 0;
    hw_read_regs(REG_CHIP_ID, &chip_id, 1);
    if (chip_id != BMI270_CHIP_ID) {
        ESP_LOGW(TAG, "CHIP_ID=0x%02x (expect 0x%02x)", chip_id, BMI270_CHIP_ID);
        i2c_master_bus_rm_device(s_dev); s_dev = NULL;
        return ESP_ERR_NOT_FOUND;
    }

    s_mode = IMU_MODE_HW_I2C;

    if (bmi270_load_config() != ESP_OK) {
        i2c_master_bus_rm_device(s_dev); s_dev = NULL;
        s_mode = IMU_MODE_NONE;
        return ESP_FAIL;
    }
    bmi270_configure_sensors();

    s_ready = true;
    ESP_LOGI(TAG, "BMI270 ready via shared hw-I2C (addr=0x%02x)", BMI270_ADDR);
    return ESP_OK;
}

esp_err_t imu_mpu6886_init(void)
{
    if (s_ready) return ESP_OK;

    si2c_gpio_init();
    vTaskDelay(pdMS_TO_TICKS(50));

    si2c_scan_bus();

    /* CHIP_ID 確認 */
    uint8_t chip_id = 0;
    esp_err_t ret = si2c_read_regs(BMI270_ADDR, REG_CHIP_ID, &chip_id, 1);
    if (ret != ESP_OK || chip_id != BMI270_CHIP_ID) {
        /* アドレス 0x69 も試す */
        ret = si2c_read_regs(0x69, REG_CHIP_ID, &chip_id, 1);
        if (ret != ESP_OK || chip_id != BMI270_CHIP_ID) {
            ESP_LOGW(TAG, "BMI270 CHIP_ID=0x%02x (expect 0x%02x) — not found on "
                     "soft-I2C GPIO%d/GPIO%d",
                     chip_id, BMI270_CHIP_ID, SOFT_SDA, SOFT_SCL);
            return ESP_ERR_NOT_FOUND;
        }
        /* 0x69 で見つかった */
    }

    s_mode = IMU_MODE_SOFT_I2C;

    if (bmi270_load_config() != ESP_OK) {
        s_mode = IMU_MODE_NONE;
        return ESP_FAIL;
    }
    bmi270_configure_sensors();

    s_ready = true;
    ESP_LOGI(TAG, "BMI270 ready via soft-I2C (SDA=GPIO%d SCL=GPIO%d addr=0x%02X)",
             SOFT_SDA, SOFT_SCL, BMI270_ADDR);
    return ESP_OK;
}

bool imu_mpu6886_is_ready(void)
{
    return s_ready;
}

esp_err_t imu_mpu6886_read(imu_data_t *out)
{
    if (!out)     return ESP_ERR_INVALID_ARG;
    if (!s_ready) return ESP_ERR_INVALID_STATE;

    /* ACC_DATA_X_LSB (0x0C) から 12バイト: ACC xyz (6B) + GYR xyz (6B)
     * BMI270 は dummy byte なしで読める */
    uint8_t raw[12];
    esp_err_t ret;

    if (s_mode == IMU_MODE_HW_I2C) {
        ret = hw_read_regs(REG_ACC_DATA_X_LSB, raw, 12);
    } else {
        ret = si2c_read_regs(BMI270_ADDR, REG_ACC_DATA_X_LSB, raw, 12);
    }
    if (ret != ESP_OK) return ret;

    int16_t ax = (int16_t)((raw[1]  << 8) | raw[0]);
    int16_t ay = (int16_t)((raw[3]  << 8) | raw[2]);
    int16_t az = (int16_t)((raw[5]  << 8) | raw[4]);
    int16_t gx = (int16_t)((raw[7]  << 8) | raw[6]);
    int16_t gy = (int16_t)((raw[9]  << 8) | raw[8]);
    int16_t gz = (int16_t)((raw[11] << 8) | raw[10]);

    out->ax = (float)ax * ACCEL_SCALE;
    out->ay = (float)ay * ACCEL_SCALE;
    out->az = (float)az * ACCEL_SCALE;
    out->gx = (float)gx * GYRO_SCALE;
    out->gy = (float)gy * GYRO_SCALE;
    out->gz = (float)gz * GYRO_SCALE;
    return ESP_OK;
}
