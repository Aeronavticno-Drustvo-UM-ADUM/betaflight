/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#define TARGET_BOARD_IDENTIFIER "SATB"

// Pin remaps in target.c targetPreInit()
#define TARGET_PREINIT

// Board defaults in config.c targetConfiguration(): MAVLink on UART1, GPS on UART2, PWM motors
#define USE_TARGET_CONFIG
#define USE_CONFIG_DEFAULTS_ONLY  // never load a saved config: always boot on the defaults above (config/config.c readEEPROM)

// Servo driver only: no real sensors, config over MSP, MAVLink telemetry
#define LED0_PIN                PC15

// Servo driver mode: no gyro/PID/RX tasks, servos are driven from MAVLink (see io/servo_driver.c)
#define USE_SERVO_DRIVER
#define USE_SERVO_DRIVER_DIAG   // on-chip diagnostic counters (servoDriverDiag), read over SWD
#define USE_FAKE_GYRO
#define USE_FAKE_ACC
#define USE_VCP
#define USE_UART1
#define USE_UART2
#define USE_UART3
// RX DMA ring per UART (default 128 B): 512 B holds 11 ms of the master link at 460800 baud
#define UART_RX_BUFFER_SIZE     512

#define SERIAL_PORT_COUNT       4

#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6

#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

// Features dropped to fit 128 KB flash / 20 KB RAM
#undef USE_GYRO_REGISTER_DUMP
#undef USE_IMU_CALC
#undef USE_PPM
#undef USE_SERIALRX_CRSF
#undef USE_SERIALRX_GHST
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SPEKTRUM
#undef USE_SERIALRX_SUMD
#undef USE_BRUSHED_ESC_AUTODETECT
#undef USE_ACRO_TRAINER
#undef USE_BLACKBOX
#undef USE_CLI_BATCH
#undef USE_RUNAWAY_TAKEOFF
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_SMARTPORT
#undef USE_RESOURCE_MGMT

// DShot output only (timer-DMA driver); no burst, telemetry, bit-bang or ESC sensor
#define USE_DSHOT
#undef USE_DSHOT_DMAR
#undef USE_DSHOT_TELEMETRY
#undef USE_DSHOT_BITBANG
#undef USE_ESC_SENSOR

// GPS: only enabled by common_pre.h for >256 KB parts
#define USE_GPS
#define USE_GPS_UBLOX
#define GPS_UBLOX_NAV_RATE_HZ   8   // owner 2026-12-08: M10 at 8 Hz
#define TASK_GPS_RATE           1000    // owner 2026-12-08: parse GPS bytes every 1 ms, ADUM_GPS_PVT sent right after a solution

// Compass of the GPS module (QMC5883L or HMC5883L, auto-detected) on I2C1, sent as ADUM_MAGNETOMETER
// I2C1 on PB8/PB9 needs the AFIO remap in target.c (PB6/PB7 are UART1). Interrupt driven, no DMA.
#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL                PB8
#define I2C1_SDA                PB9
#define I2C1_CLOCKSPEED         400     // kHz; the default 800 is above the 400 kHz both compass chips support
#define USE_MAG
#define USE_MAG_QMC5883
#define USE_MAG_HMC5883
#define MAG_I2C_INSTANCE        (I2CDEV_1)

// Only enabled by common_pre.h for >256 KB parts
//#define USE_TELEMETRY_MAVLINK

#define TARGET_IO_PORTA         0xffff
#define TARGET_IO_PORTB         0xffff
#define TARGET_IO_PORTC         ( BIT(13) | BIT(14) | BIT(15) )

#define USABLE_TIMER_CHANNEL_COUNT 9
#define USED_TIMERS             ( TIM_N(1) | TIM_N(2) | TIM_N(3) )
