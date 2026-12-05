// Everything that touches the board's hardware directly: pins, bus addresses, and small drivers for
// the display, touch, IMU, power chip, RTC, button, sensors and haptics (board.c). The rest of
// the firmware only talks to the hardware through this file and audio.h.
//
// Written for the Waveshare ESP32-S3-Touch-AMOLED-1.75. The pin map comes from Waveshare's
// HARDWARE_REFERENCE.md (github.com/waveshareteam/ESP32-S3-Touch-AMOLED-1.75).
//
// Different board or wiring? Change the BOARD_* numbers below: they're GPIO numbers unless they say
// otherwise, and nothing else in the firmware hard-codes a pin. A different panel or touch chip
// also means changing board.c (the panel's init sequence, its column offset, the touch mirroring);
// a non-square panel can't be turned 90 degrees (BOARD_ROTATION in orient.h). If your IMU is
// mounted differently, fix its axes with IMU_SCREEN_X/Y/Z in senses.h. Parts that are missing are
// just logged at start-up and he does without them, except the display and the I2C bus.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "orient.h"  // BOARD_ROTATION: which way up the case holds the board (set it there)

// Panel size in pixels. The engine draws at whatever size it's given, so another round panel
// mostly needs these two changed (plus board.c's init sequence).
#define BOARD_LCD_W 466
#define BOARD_LCD_H 466

// CO5300 AMOLED on QSPI (SPI2)
#define BOARD_LCD_CS 12
#define BOARD_LCD_PCLK 38
#define BOARD_LCD_D0 4
#define BOARD_LCD_D1 5
#define BOARD_LCD_D2 6
#define BOARD_LCD_D3 7
#define BOARD_LCD_RST 39
#define BOARD_LCD_X_GAP 6  // the panel's RAM starts 6 columns in from the visible glass
// The QSPI clock. The SPI clock divides 80 MHz, so it's 80 or 40. 80 glitched the picture on the
// real board (these pins go through the GPIO matrix, not the SPI's own fast pins), so 40. main.c
// also uses this to estimate how long a frame takes to send.
#define BOARD_LCD_PCLK_HZ (40 * 1000 * 1000)

// The onboard I2C bus, shared by touch 0x5A, IMU 0x6B, power chip 0x34, IO expander 0x20, RTC 0x51
// and the two audio codecs
#define BOARD_I2C_SCL 14
#define BOARD_I2C_SDA 15
#define BOARD_TOUCH_RST 40
#define BOARD_TOUCH_INT 11
#define BOARD_BOOT_BUTTON 0  // reads low while pressed; also a light-sleep wake source

// ES7210 microphone ADC on I2S (it shares its clocks with the ES8311 speaker codec)
#define BOARD_I2S_MCLK 42
#define BOARD_I2S_BCLK 9
#define BOARD_I2S_WS 45
#define BOARD_I2S_DIN 10
// ES8311 speaker codec (0x18 on the shared I2C bus) and its NS4150B amplifier,
// which drives the 2-pin speaker connector (fit a 4-8 ohm, 1-3 W speaker)
#define BOARD_I2S_DOUT 8
#define BOARD_SPEAKER_PA 46  // the amplifier's enable pin
// The two front mics (ES7210 MIC1 and MIC2), used to tell which side a sound came from. The
// spacing between them, in metres, scales how far he turns towards a sound. If he turns the wrong
// way, set BOARD_MIC_SWAP to 1, or send "set sense.ears_flip 1" over the serial console
// (console.h) to try it without reflashing. Both are worth checking on a new board: see docs/editing.md.
#define BOARD_MIC_SPACING_M 0.03f
#define BOARD_MIC_SWAP 0

esp_err_t board_i2c_init(i2c_master_bus_handle_t* out_bus);

// Display. Pixels are RGB565, big-endian (PET_FMT_RGB565_SWAPPED).
// The panel only accepts even-aligned windows: x, y, w, h must all be even.
// board_display_push() is asynchronous; the buffer must not be reused until
// board_display_wait() has been called once for that push. Windows are in the panel's own
// coordinates: the engine already draws turned by BOARD_ROTATION (pet_set_screen_turn).
esp_err_t board_display_init(void);
void board_display_brightness(uint8_t level);
void board_display_push(int x, int y, int w, int h, const void* pixels);
void board_display_wait(void);
// The panel's tearing-effect (TE) pulse. Waveshare's pin map doesn't list it; it was found on
// GPIO13 by probing. It comes 60 times a second, at the start of each refresh of the glass, once
// the init sequence turns it on (command 0x35). The glass refreshes top to bottom once a period,
// and main.c times its sends to stay behind that refresh, so the glass never shows half of one
// frame and half of the next. On a board without it, everything still works, just with the odd tear.
#define BOARD_LCD_TE 13
bool board_te_init(void);              // false: no pulse seen, so nothing waits for it
bool board_te_ok(void);
bool board_te_wait(int timeout_ms);    // until the next refresh starts
int64_t board_te_last(void);           // when the last one started (esp_timer us)
int board_te_period(void);             // us between them (measured)
uint32_t board_te_count(void);         // refreshes so far
// Panel sleep (dark, a few uA, keeping its picture); waking takes ~120 ms. No pushes while asleep.
void board_display_sleep(bool sleep);

esp_err_t board_touch_init(i2c_master_bus_handle_t bus);
bool board_touch_read(int* x, int* y);  // true while a finger is down; x, y in upright pixels
void board_touch_info(int* n, int* strength, int* spread);  // the last read's fingers, how hard, how far apart (px)

esp_err_t board_imu_init(i2c_master_bus_handle_t bus);
bool board_imu_read(float accel_g[3], float gyro_dps[3]);  // in the chip's own axes (senses.h maps them to the screen)
bool board_imu_temp(float* celsius);                   // the IMU's die temperature
void board_imu_low_power(bool low);                    // for the nap: accelerometer only, 21 Hz

// Optional external temperature sensor (Sensirion SHT40/41/45) on the 8-pin
// header: 3V3 (pin 3), GND (pin 2), SDA = GPIO17 (pin 6), SCL = GPIO18 (pin 7).
// It gets its own I2C bus (I2C_NUM_1) so the onboard bus is left alone. The haptic driver below
// shares it.
#define BOARD_EXT_SDA 17
#define BOARD_EXT_SCL 18
bool board_ext_temp_init(void);                     // true if a sensor answered
void board_ext_temp_start(void);                    // kick off a measurement (~9 ms)
bool board_ext_temp_fetch(float* celsius, float* rh);

// ESP32-S3 die temperature: the hottest thing on the board, used to correct for self-heating.
bool board_chip_temp(float* celsius);

void board_button_init(void);
bool board_button_pressed(void);

// The chip's light sleep, for the nap: everything stays in memory and it carries on where it left
// off. Wakes after `ms`, or at once (returning true) when the touch controller signals or BOOT goes
// down. Only used on battery, because the USB serial port drops while the chip sleeps.
bool board_light_sleep(int ms);

// AXP2101 power management (0x34 on the shared bus): charging setup and battery level.
// The setup follows Waveshare's own example: the battery temperature (TS) input is
// switched off because this board has no thermistor (left on, charging misbehaves).
// It charges at 300 mA to 4.2 V, which is gentle on the small 400-600 mAh cells that fit a case.
// For a bigger cell, raise BOARD_CHARGE_CODE in board.c (10 = 400 mA).
esp_err_t board_pmu_init(i2c_master_bus_handle_t bus);
// percent: 0..100, or -1 with no battery connected. plugged_in: USB power present.
bool board_battery_read(float* percent, bool* plugged_in);
// How it charges (charge.c): the voltage it charges up to (1 = 4.0 V, about 80%; 3 = 4.2 V, full)
// and the current (0 = paused, 4 = 100 mA, 8 = 200 mA, 9 = 300 mA). Codes are the AXP2101's own.
// board_charge_code_normal() is the usual daytime current's code.
void board_charge_set(int volt_code, int current_code);
int board_charge_code_normal(void);
// Switch the board off (the power chip cuts the power) until PWR is pressed or it's plugged in again.
bool board_power_off(void);
bool board_power_key(void);  // PWR was given a short press since the last time this was asked

// PCF85063 real-time clock (0x51 on the shared bus). It keeps UTC (in 24-hour
// mode) for as long as the board has any power, USB or battery. With neither
// it stops, and remembers that it did: board_rtc_read() then returns false until
// it's set again.
esp_err_t board_rtc_init(i2c_master_bus_handle_t bus);
bool board_rtc_read(struct tm* utc);
bool board_rtc_write(const struct tm* utc);

// Haptics (an optional add-on). Either a DRV2605L haptic driver board on the header
// bus (SDA = GPIO17, SCL = GPIO18, 3V3, GND; it shares the bus with the SHT4x)
// driving a 10 mm LRA (BOARD_HAPTIC_LRA 1, and set its resonant frequency) or an ERM (0);
// or a 3 V coin vibration motor switched by an N-MOSFET from GPIO16 (header
// pin 8), with a flyback diode across the motor. With nothing fitted it does no harm.
#define BOARD_HAPTIC_LRA 1
#define BOARD_HAPTIC_LRA_HZ 175.f  // the LRA's resonant frequency, from its datasheet
#define BOARD_HAPTIC_PWM_GPIO 16  // -1: no PWM motor
bool board_haptic_init(void);
void board_haptic_set(float level);  // 0..1
