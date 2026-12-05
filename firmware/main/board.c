// The board drivers behind board.h, one section per part. Most are thin: the panel and touch use
// Espressif's esp_lcd components, the IMU the qmi8658 component, and the power chip, RTC, SHT4x
// and haptic driver are a handful of I2C register writes each. Pins and addresses live in board.h.
#include "board.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "driver/temperature_sensor.h"
#include "esp_check.h"
#include "esp_sleep.h"
#include "esp_lcd_co5300.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch_cst9217.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "qmi8658.h"

static const char* TAG = "board";

// ------------------------------------------------------------------ I2C

esp_err_t board_i2c_init(i2c_master_bus_handle_t* out_bus) {
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&cfg, out_bus);
}

// -------------------------------------------------------------- display

static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t s_panel;
static SemaphoreHandle_t s_done;

// Vendor init sequence for this panel (from the board's ESP-IDF BSP). A different panel needs its
// own sequence here. 0x2A / 0x2B set the column and row range: columns 6..471 match BOARD_LCD_X_GAP.
static const co5300_lcd_init_cmd_t s_init_cmds[] = {
    {0xFE, (uint8_t[]){0x20}, 1, 0},
    {0x19, (uint8_t[]){0x10}, 1, 0},
    {0x1C, (uint8_t[]){0xA0}, 1, 0},
    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},  // 16-bit colour
    {0x35, (uint8_t[]){0x00}, 1, 0},  // tearing-effect line on (BOARD_LCD_TE)
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xFF}, 1, 0},  // brightness (main.c sets its own straight after)
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x06, 0x01, 0xD7}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xD1}, 4, 600},
    {0x11, NULL, 0, 600},  // sleep out
    {0x29, NULL, 0, 0},    // display on
};

// Called from the SPI interrupt as each push finishes: one give per push, taken by board_display_wait()
static bool on_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t* edata, void* ctx) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_done, &woken);
    return woken == pdTRUE;
}

esp_err_t board_display_init(void) {
    s_done = xSemaphoreCreateCounting(8, 0);

    // Largest single push: 32 full-width rows. main.c sends 16-row chunks, so there's room to spare.
    const spi_bus_config_t bus = CO5300_PANEL_BUS_QSPI_CONFIG(BOARD_LCD_PCLK, BOARD_LCD_D0, BOARD_LCD_D1,
                                                              BOARD_LCD_D2, BOARD_LCD_D3,
                                                              BOARD_LCD_W * 32 * 2);
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi bus");

    esp_lcd_panel_io_spi_config_t io_cfg = CO5300_PANEL_IO_QSPI_CONFIG(BOARD_LCD_CS, on_color_done, NULL);
    io_cfg.pclk_hz = BOARD_LCD_PCLK_HZ;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &s_io), TAG, "io");

    co5300_vendor_config_t vendor = {
        .init_cmds = s_init_cmds,
        .init_cmds_size = sizeof(s_init_cmds) / sizeof(s_init_cmds[0]),
        .flags = {.use_qspi_interface = 1},
    };
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = BOARD_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_co5300(s_io, &panel_cfg, &s_panel), TAG, "panel");
    esp_lcd_panel_set_gap(s_panel, BOARD_LCD_X_GAP, 0);
    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);
    esp_lcd_panel_disp_on_off(s_panel, true);
    return ESP_OK;
}

static void panel_cmd(uint8_t cmd, const void* data, size_t n) {
    // QSPI command framing: opcode 0x02 (write) in the top byte, the panel command in bits 15..8
    esp_lcd_panel_io_tx_param(s_io, (int)((0x02u << 24) | ((uint32_t)cmd << 8)), data, n);
}

void board_display_brightness(uint8_t level) { panel_cmd(0x51, &level, 1); }

// Plain sleep-in, not the driver's deep standby, which loses the picture and needs a full init to come back.
void board_display_sleep(bool sleep) {
    if (sleep) {
        panel_cmd(0x28, NULL, 0);  // display off
        panel_cmd(0x10, NULL, 0);  // sleep in
        vTaskDelay(pdMS_TO_TICKS(10));
    } else {
        panel_cmd(0x11, NULL, 0);  // sleep out: its supplies need ~120 ms
        vTaskDelay(pdMS_TO_TICKS(120));
        panel_cmd(0x29, NULL, 0);  // display on
    }
}

void board_display_push(int x, int y, int w, int h, const void* pixels) {
    esp_lcd_panel_draw_bitmap(s_panel, x, y, x + w, y + h, pixels);
}

void board_display_wait(void) { xSemaphoreTake(s_done, portMAX_DELAY); }

// --------------------------------------------------------- tearing effect

// The TE pin's rising edge is timestamped in an interrupt. The period starts at 60 Hz and is then
// measured from the pulses themselves.
static volatile int64_t s_te_at;
static volatile int s_te_period = 16667;
static volatile uint32_t s_te_n;
static SemaphoreHandle_t s_te_sem;
static bool s_te_ok;

// The GPIO interrupt service (used by the touch controller's INT and the panel's TE), installed once
static bool gpio_isr_ready(void) {
    static bool ready;
    if (!ready) {
        const esp_err_t e = gpio_install_isr_service(0);
        ready = e == ESP_OK || e == ESP_ERR_INVALID_STATE;
    }
    return ready;
}

static void IRAM_ATTR te_isr(void* arg) {
    const int64_t now = esp_timer_get_time();
    const int64_t gap = now - s_te_at;
    if (gap > 8000 && gap < 40000) s_te_period = (s_te_period * 7 + (int)gap) / 8;  // smoothed; ignores missed or doubled pulses
    s_te_at = now;
    s_te_n++;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_te_sem, &woken);
    if (woken) portYIELD_FROM_ISR();
}

bool board_te_init(void) {
    s_te_sem = xSemaphoreCreateBinary();
    if (!s_te_sem) return false;
    gpio_config_t io = {.pin_bit_mask = 1ULL << BOARD_LCD_TE, .mode = GPIO_MODE_INPUT, .intr_type = GPIO_INTR_POSEDGE};
    if (gpio_config(&io) != ESP_OK) return false;
    if (!gpio_isr_ready() || gpio_isr_handler_add(BOARD_LCD_TE, te_isr, NULL) != ESP_OK) return false;
    const uint32_t n0 = s_te_n;
    vTaskDelay(pdMS_TO_TICKS(60));  // about 3.6 refreshes: at least 2 pulses means it's really there
    s_te_ok = s_te_n - n0 >= 2;
    ESP_LOGI(TAG, "tearing effect on GPIO%d: %s", BOARD_LCD_TE, s_te_ok ? "yes, frames sync to the glass" : "no pulse");
    return s_te_ok;
}

bool board_te_ok(void) { return s_te_ok; }
bool board_te_wait(int timeout_ms) {
    xSemaphoreTake(s_te_sem, 0);  // clear a stale pulse, so this waits for a fresh one
    return xSemaphoreTake(s_te_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
int64_t board_te_last(void) { return s_te_at; }
int board_te_period(void) { return s_te_period; }
uint32_t board_te_count(void) { return s_te_n; }

// ---------------------------------------------------------------- touch

static esp_lcd_touch_handle_t s_touch;
// Reading the CST9217 is a ~3 ms I2C transfer, so it's only read when it has news: its INT pin
// falls when a touch report is ready, and while a finger is down it's read every time until the
// finger lifts. There's also a slow poll (every 250 ms) in case an interrupt is ever missed.
static volatile bool s_touch_irq = true;
static bool s_touching, s_touch_isr;
static int64_t s_touch_polled;

static void IRAM_ATTR touch_isr(void* arg) { s_touch_irq = true; }

static void touch_irq_arm(void) {
    if (s_touch_isr) gpio_set_intr_type(BOARD_TOUCH_INT, GPIO_INTR_NEGEDGE);
}

esp_err_t board_touch_init(i2c_master_bus_handle_t bus) {
    esp_lcd_panel_io_handle_t tp_io = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_cfg = ESP_LCD_TOUCH_IO_I2C_CST9217_CONFIG();
    tp_io_cfg.scl_speed_hz = 400000;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i2c(bus, &tp_io_cfg, &tp_io), TAG, "touch io");
    const esp_lcd_touch_config_t cfg = {
        .x_max = BOARD_LCD_W,
        .y_max = BOARD_LCD_H,
        .rst_gpio_num = BOARD_TOUCH_RST,
        .int_gpio_num = BOARD_TOUCH_INT,
        .levels = {.reset = 0, .interrupt = 0},
        .flags = {.swap_xy = 0, .mirror_x = 1, .mirror_y = 1},  // this board's touch layer reads rotated 180 degrees from the panel
    };
    ESP_RETURN_ON_ERROR(esp_lcd_touch_new_i2c_cst9217(tp_io, &cfg, &s_touch), TAG, "touch");
    if (gpio_isr_ready() && gpio_isr_handler_add(BOARD_TOUCH_INT, touch_isr, NULL) == ESP_OK) {
        s_touch_isr = true;
        touch_irq_arm();
        gpio_intr_enable(BOARD_TOUCH_INT);
    } else {
        ESP_LOGW(TAG, "no touch interrupt: reading touch every frame");
    }
    return ESP_OK;
}

bool board_touch_read(int* x, int* y) {
    if (!s_touch) return false;
    const int64_t now = esp_timer_get_time();
    if (s_touch_isr && !s_touch_irq && !s_touching && now - s_touch_polled < 250000) return false;
    s_touch_irq = false;
    s_touch_polled = now;
    s_touching = false;
    if (esp_lcd_touch_read_data(s_touch) != ESP_OK) return false;
    esp_lcd_touch_point_data_t pt;
    uint8_t n = 0;
    if (esp_lcd_touch_get_data(s_touch, &pt, &n, 1) != ESP_OK || n == 0) return false;
    s_touching = true;
    orient_from_panel(BOARD_LCD_W, BOARD_ROTATION, pt.x, pt.y, x, y);  // panel pixels to upright
    return true;
}

// ------------------------------------------------------------------ IMU

// QMI8658 at 0x6B: +-4 g and +-1024 deg/s, both at 250 Hz. A wider accelerometer range would
// catch harder knocks but make gentle tilts noisier.
static qmi8658_dev_t s_imu;
static bool s_imu_ok;

esp_err_t board_imu_init(i2c_master_bus_handle_t bus) {
    ESP_RETURN_ON_ERROR(qmi8658_init(&s_imu, bus, QMI8658_ADDRESS_HIGH), TAG, "imu");
    qmi8658_set_accel_range(&s_imu, QMI8658_ACCEL_RANGE_4G);
    qmi8658_set_accel_odr(&s_imu, QMI8658_ACCEL_ODR_250HZ);
    qmi8658_set_gyro_range(&s_imu, QMI8658_GYRO_RANGE_1024DPS);
    qmi8658_set_gyro_odr(&s_imu, QMI8658_GYRO_ODR_250HZ);
    qmi8658_enable_sensors(&s_imu, QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
    s_imu_ok = true;
    return ESP_OK;
}

bool board_imu_read(float accel_g[3], float gyro_dps[3]) {
    if (!s_imu_ok) return false;
    // Accelerometer and gyro in one read, since their registers are consecutive (AX_L..GZ_H): one I2C transfer a frame, not two
    uint8_t b[12];
    if (qmi8658_read_register(&s_imu, QMI8658_AX_L, b, sizeof(b)) != ESP_OK) return false;
    const float ka = 1.f / (float)s_imu.accel_lsb_div, kg = 1.f / (float)s_imu.gyro_lsb_div;
    for (int i = 0; i < 3; i++) {
        accel_g[i] = (float)(int16_t)((b[2 * i + 1] << 8) | b[2 * i]) * ka;
        gyro_dps[i] = (float)(int16_t)((b[2 * i + 7] << 8) | b[2 * i + 6]) * kg;
    }
    return true;
}

bool board_imu_temp(float* celsius) { return s_imu_ok && qmi8658_read_temp(&s_imu, celsius) == ESP_OK; }

void board_imu_low_power(bool low) {
    if (!s_imu_ok) return;
    if (low) {  // the low-power rates are accelerometer-only, so the gyro goes off
        qmi8658_enable_sensors(&s_imu, QMI8658_ENABLE_ACCEL);
        qmi8658_set_accel_odr(&s_imu, QMI8658_ACCEL_ODR_LOWPOWER_21HZ);
    } else {
        qmi8658_set_accel_odr(&s_imu, QMI8658_ACCEL_ODR_250HZ);
        qmi8658_enable_sensors(&s_imu, QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
    }
}

// -------------------------------------------------- external temperature

static i2c_master_bus_handle_t s_ext_bus;
static i2c_master_dev_handle_t s_sht;

// The header's own I2C bus (GPIO17/18), shared by the optional add-ons. Created on first use.
static i2c_master_bus_handle_t ext_bus(void) {
    if (s_ext_bus) return s_ext_bus;
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = BOARD_EXT_SDA,
        .scl_io_num = BOARD_EXT_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&cfg, &s_ext_bus) != ESP_OK) s_ext_bus = NULL;
    return s_ext_bus;
}

static uint8_t sht_crc(const uint8_t* d) {  // CRC-8, poly 0x31, init 0xFF
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
    return crc;
}

bool board_ext_temp_init(void) {
    if (!ext_bus()) return false;
    static const uint16_t addrs[] = {0x44, 0x45};  // SHT4x-A / SHT4x-B
    for (int i = 0; i < 2; i++) {
        if (i2c_master_probe(s_ext_bus, addrs[i], 20) != ESP_OK) continue;
        const i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addrs[i],
                                         .scl_speed_hz = 100000};
        if (i2c_master_bus_add_device(s_ext_bus, &dev, &s_sht) == ESP_OK) {
            ESP_LOGI(TAG, "SHT4x temperature sensor at 0x%02X", addrs[i]);
            return true;
        }
    }
    return false;
}

void board_ext_temp_start(void) {
    if (!s_sht) return;
    const uint8_t cmd = 0xFD;  // measure temperature and humidity, high precision, no heater
    i2c_master_transmit(s_sht, &cmd, 1, 20);
}

bool board_ext_temp_fetch(float* celsius, float* rh) {
    uint8_t d[6];
    if (!s_sht || i2c_master_receive(s_sht, d, sizeof(d), 20) != ESP_OK) return false;
    if (sht_crc(d) != d[2] || sht_crc(d + 3) != d[5]) return false;
    *celsius = -45.f + 175.f * (float)((d[0] << 8) | d[1]) / 65535.f;
    *rh = -6.f + 125.f * (float)((d[3] << 8) | d[4]) / 65535.f;
    return true;
}

// The ESP32-S3's own die temperature sensor, set up on first use
static temperature_sensor_handle_t s_tsens;

bool board_chip_temp(float* celsius) {
    if (!s_tsens) {
        const temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        if (temperature_sensor_install(&cfg, &s_tsens) != ESP_OK || temperature_sensor_enable(s_tsens) != ESP_OK) {
            s_tsens = NULL;
            return false;
        }
    }
    return temperature_sensor_get_celsius(s_tsens, celsius) == ESP_OK;
}

// --------------------------------------------------------------- button

void board_button_init(void) {
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << BOARD_BOOT_BUTTON,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
}

bool board_button_pressed(void) { return gpio_get_level(BOARD_BOOT_BUTTON) == 0; }

// ---------------------------------------------------------- light sleep

bool board_light_sleep(int ms) {
    // Wake sources: the touch controller pulls its INT low on a touch, and BOOT reads low while pressed
    gpio_wakeup_enable(BOARD_TOUCH_INT, GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable(BOARD_BOOT_BUTTON, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    esp_sleep_enable_timer_wakeup((uint64_t)(ms > 1 ? ms : 1) * 1000u);
    esp_light_sleep_start();
    const bool pin = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO;
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    gpio_wakeup_disable(BOARD_TOUCH_INT);
    gpio_wakeup_disable(BOARD_BOOT_BUTTON);
    touch_irq_arm();  // the wake-up setting replaced its edge interrupt, so put that back
    if (pin) s_touch_irq = true;
    return pin;
}

// ------------------------------------------------------------------ PMU

static i2c_master_dev_handle_t s_pmu;

static int pmu_read(uint8_t reg) {
    uint8_t v = 0;
    if (!s_pmu || i2c_master_transmit_receive(s_pmu, &reg, 1, &v, 1, 20) != ESP_OK) return -1;
    return v;
}

static void pmu_write(uint8_t reg, uint8_t v) {
    const uint8_t b[2] = {reg, v};
    if (s_pmu) i2c_master_transmit(s_pmu, b, 2, 20);
}

static void pmu_update(uint8_t reg, uint8_t keep_mask, uint8_t set) {
    const int v = pmu_read(reg);
    if (v >= 0) pmu_write(reg, (uint8_t)((v & keep_mask) | set));
}

// Off, for good: the AXP2101's soft power-off (COMMON_CONFIG bit 0, XPowersLib's shutdown()). It stays
// off until PWR is pressed or the power is plugged in again. False if there's no power chip to ask.
#define AXP_COMMON_CONFIG 0x10
bool board_power_off(void) {
    if (!s_pmu) return false;
    pmu_update(AXP_COMMON_CONFIG, 0xFE, 0x01);
    return true;
}

// Register map from lewisxhe/XPowersLib (REG/AXP2101Constants.h), as used by Waveshare's example
#define AXP_STATUS1 0x00       // bit5 VBUS good, bit3 battery present
#define AXP_STATUS2 0x01       // bits6:5 01 = charging, 10 = discharging; bit3 0 = VBUS in
#define AXP_ADC_CTRL 0x30      // bit0 battery voltage, bit1 TS, bit2 VBUS, bit3 system voltage
#define AXP_TS_CTRL 0x50
#define AXP_ICC_CHG 0x62       // constant charge current, low 5 bits (9 = 300 mA, 10 = 400 mA)
#define AXP_CV_CHG 0x64        // charge voltage, low 3 bits (3 = 4.2 V)
#define AXP_INTEN2 0x41        // interrupts on: bit3 the PWR button, a short press
#define AXP_INTSTS2 0x49       // ...and whether each happened (write 1 to clear it)
#define AXP_BAT_DET 0x68       // bit0 battery detection
#define AXP_BAT_PERCENT 0xA4   // fuel gauge, 0..100
#define BOARD_CHARGE_CODE 9    // the usual charge current: 300 mA. Raise it for a bigger cell (10 = 400 mA)

// How it charges: the voltage it charges up to (AXP2101 codes: 1 = 4.0 V, about 80%; 2 = 4.1 V; 3 = 4.2 V,
// full) and the current (0 = none, 4 = 100 mA, 8 = 200 mA, 9 = 300 mA; XPowersLib's values). Only
// written when it changes.
void board_charge_set(int volt_code, int current_code) {
    static int s_v = -1, s_i = -1;
    if (!s_pmu) return;
    if (volt_code != s_v) pmu_update(AXP_CV_CHG, 0xF8, (uint8_t)(volt_code & 7));
    if (current_code != s_i) pmu_update(AXP_ICC_CHG, 0xE0, (uint8_t)(current_code & 31));
    s_v = volt_code, s_i = current_code;
}
int board_charge_code_normal(void) { return BOARD_CHARGE_CODE; }


esp_err_t board_pmu_init(i2c_master_bus_handle_t bus) {
    if (i2c_master_probe(bus, 0x34, 50) != ESP_OK) return ESP_ERR_NOT_FOUND;
    const i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x34,
                                     .scl_speed_hz = 400000};
    esp_err_t err = i2c_master_bus_add_device(bus, &dev, &s_pmu);
    if (err != ESP_OK) return err;
    pmu_update(AXP_TS_CTRL, 0xF0, 0x10);         // TS pin: no thermistor on this board
    pmu_update(AXP_ADC_CTRL, (uint8_t)~0x02, 0x0D);  // TS measurement off; battery, VBUS, system voltage on
    pmu_update(AXP_BAT_DET, 0xFF, 0x01);         // detect the battery
    pmu_update(AXP_ICC_CHG, 0xE0, BOARD_CHARGE_CODE);
    pmu_update(AXP_CV_CHG, 0xF8, 3);              // 4.2 V
    pmu_update(AXP_INTEN2, (uint8_t)~0x08, 0x08);  // a short press of PWR (a long one still switches it off)
    pmu_write(AXP_INTSTS2, 0xFF);                  // clear any presses from before start-up
    float pct;
    bool usb;
    board_battery_read(&pct, &usb);
    ESP_LOGI(TAG, "AXP2101: battery %s%.0f%%, USB %s", pct < 0.f ? "none " : "", pct < 0.f ? 0.f : pct, usb ? "in" : "out");
    return ESP_OK;
}

bool board_power_key(void) {
    if (!s_pmu) return false;
    const int st = pmu_read(AXP_INTSTS2);
    if (st < 0 || !(st & 0x08)) return false;
    pmu_write(AXP_INTSTS2, 0x08);
    return true;
}

// With no power chip answering, it reports "no battery, on USB", so power.h never treats it as
// running on battery.
bool board_battery_read(float* percent, bool* plugged_in) {
    const int s1 = pmu_read(AXP_STATUS1), s2 = pmu_read(AXP_STATUS2);
    if (s1 < 0 || s2 < 0) {
        *percent = -1.f;
        *plugged_in = true;
        return false;
    }
    *plugged_in = (s1 & 0x20) && !(s2 & 0x08);
    if (!(s1 & 0x08)) {
        *percent = -1.f;
        return false;
    }
    const int p = pmu_read(AXP_BAT_PERCENT);
    *percent = p < 0 ? -1.f : (float)(p > 100 ? 100 : p);
    return p >= 0;
}

// ------------------------------------------------------------------ RTC

static i2c_master_dev_handle_t s_rtc;

#define RTC_CONTROL_1 0x00  // bit5 STOP, bit1 12_24 (0 = 24-hour)
#define RTC_SECONDS 0x04    // bit7 OS: the oscillator stopped (lost power); then seconds, minutes, hours,
                            // days, weekdays, months, years, all BCD

static int bcd(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t to_bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

esp_err_t board_rtc_init(i2c_master_bus_handle_t bus) {
    if (i2c_master_probe(bus, 0x51, 50) != ESP_OK) return ESP_ERR_NOT_FOUND;
    const i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x51,
                                     .scl_speed_hz = 400000};
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev, &s_rtc), TAG, "rtc");
    uint8_t reg = RTC_CONTROL_1, c1 = 0;
    if (i2c_master_transmit_receive(s_rtc, &reg, 1, &c1, 1, 20) == ESP_OK && (c1 & 0x22)) {
        const uint8_t b[2] = {RTC_CONTROL_1, (uint8_t)(c1 & ~0x22)};  // running, 24-hour
        i2c_master_transmit(s_rtc, b, 2, 20);
    }
    return ESP_OK;
}

bool board_rtc_read(struct tm* utc) {
    uint8_t reg = RTC_SECONDS, r[7];
    if (!s_rtc || i2c_master_transmit_receive(s_rtc, &reg, 1, r, sizeof(r), 20) != ESP_OK) return false;
    if (r[0] & 0x80) return false;  // it lost power at some point: the time is junk
    *utc = (struct tm){
        .tm_sec = bcd(r[0] & 0x7F),
        .tm_min = bcd(r[1] & 0x7F),
        .tm_hour = bcd(r[2] & 0x3F),
        .tm_mday = bcd(r[3] & 0x3F),
        .tm_wday = r[4] & 0x07,
        .tm_mon = bcd(r[5] & 0x1F) - 1,
        .tm_year = bcd(r[6]) + 100,  // 20xx
    };
    return true;
}

bool board_rtc_write(const struct tm* utc) {
    if (!s_rtc || utc->tm_year < 100 || utc->tm_year > 199) return false;
    const uint8_t b[8] = {RTC_SECONDS,           to_bcd(utc->tm_sec), to_bcd(utc->tm_min),
                          to_bcd(utc->tm_hour),  to_bcd(utc->tm_mday), (uint8_t)utc->tm_wday,
                          to_bcd(utc->tm_mon + 1), to_bcd(utc->tm_year - 100)};
    return i2c_master_transmit(s_rtc, b, sizeof(b), 20) == ESP_OK;  // also clears OS: the time is good again
}

// -------------------------------------------------------------- haptics
//
// Either a TI DRV2605L haptic driver on the header bus (0x5A) running an LRA
// or ERM in real-time-playback mode (short, crisp taps), or a plain coin
// vibration motor switched by a MOSFET on BOARD_HAPTIC_PWM_GPIO (PWM). The
// DRV2605L wins if it answers. Open-loop drive, so no calibration step; the
// clamp and period values are starting points to tune by feel.

static i2c_master_dev_handle_t s_drv;
static bool s_pwm;
static int s_hap_last = -1;

static void drv_write(uint8_t reg, uint8_t v) {
    const uint8_t b[2] = {reg, v};
    i2c_master_transmit(s_drv, b, 2, 20);
}

static int drv_read(uint8_t reg) {
    uint8_t v = 0;
    return i2c_master_transmit_receive(s_drv, &reg, 1, &v, 1, 20) == ESP_OK ? v : -1;
}

bool board_haptic_init(void) {
    i2c_master_bus_handle_t bus = ext_bus();
    if (bus && i2c_master_probe(bus, 0x5A, 20) == ESP_OK) {
        const i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x5A,
                                         .scl_speed_hz = 400000};
        if (i2c_master_bus_add_device(bus, &dev, &s_drv) == ESP_OK) {
            const int id = drv_read(0x00) >> 5;  // 7 = DRV2605L, 3 = DRV2605
            drv_write(0x01, 0x00);               // out of standby
            if (BOARD_HAPTIC_LRA) {
                drv_write(0x1A, (uint8_t)((drv_read(0x1A) & 0x7F) | 0x80));  // LRA
                drv_write(0x1D, (uint8_t)((drv_read(0x1D) & ~0x20) | 0x09));  // LRA open loop, unsigned RTP
                drv_write(0x20, (uint8_t)(1000000.f / BOARD_HAPTIC_LRA_HZ / 98.46f));  // drive period, in 98.46 us steps
                drv_write(0x17, 0x60);  // overdrive clamp ~2 V: raise for stronger taps, within the LRA's rating
            } else {
                drv_write(0x1A, (uint8_t)(drv_read(0x1A) & 0x7F));  // ERM
                drv_write(0x1D, (uint8_t)(drv_read(0x1D) | 0x28));  // ERM open loop, unsigned RTP
                drv_write(0x17, 0x89);                               // ~2.9 V
            }
            drv_write(0x02, 0);     // still, to start with
            drv_write(0x01, 0x05);  // real-time playback
            ESP_LOGI(TAG, "haptics: DRV2605%s driving an %s", id == 7 ? "L" : "", BOARD_HAPTIC_LRA ? "LRA" : "ERM");
            return true;
        }
    }
    if (BOARD_HAPTIC_PWM_GPIO >= 0) {
        const ledc_timer_config_t tc = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
                                        .timer_num = LEDC_TIMER_1, .freq_hz = 25000, .clk_cfg = LEDC_AUTO_CLK};
        const ledc_channel_config_t cc = {.gpio_num = BOARD_HAPTIC_PWM_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
                                          .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_1, .duty = 0};
        s_pwm = ledc_timer_config(&tc) == ESP_OK && ledc_channel_config(&cc) == ESP_OK;
        if (s_pwm) ESP_LOGI(TAG, "haptics: PWM on GPIO%d (a coin motor via a MOSFET, if one is fitted)", BOARD_HAPTIC_PWM_GPIO);
        return s_pwm;
    }
    return false;
}

void board_haptic_set(float level) {
    const int q = level <= 0.02f ? 0 : (int)(level * 255.f + 0.5f);
    if (q == s_hap_last) return;  // only talk to it when the level changes (it's called every frame)
    s_hap_last = q;
    if (s_drv) {
        drv_write(0x02, (uint8_t)(q > 255 ? 255 : q));
    } else if (s_pwm) {  // coin motors need a kick to spin up: map 1..255 onto 30..100%
        const uint32_t duty = q ? (uint32_t)((0.3f + 0.7f * (float)q / 255.f) * 1023.f) : 0;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    }
}
