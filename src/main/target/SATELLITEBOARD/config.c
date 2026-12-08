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

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_TARGET_CONFIG

#include "config/feature.h"
#include "drivers/motor.h"
#include "drivers/serial.h"
#include "io/gps.h"
#include "io/serial.h"
#include "pg/motor.h"

// Sets one UART's function and baud rates in the default serial config
static void setPortDefaults(serialPortIdentifier_e identifier, serialPortFunction_e function, baudRate_e baudRate)
{
    const int portIndex = findSerialPortIndexByIdentifier(identifier);
    if (portIndex < 0) {
        return;
    }
    serialPortConfig_t *port = &serialConfigMutable()->portConfigs[portIndex];
    port->functionMask = function;
    port->telemetry_baudrateIndex = baudRate;
    port->gps_baudrateIndex = baudRate;
}

// Board defaults (owner, 2026-11-14): the satellite works without any saved config, so a missing or broken
// config still gives the MAVLink link to the master.
void targetConfiguration(void)
{
    setPortDefaults(SERIAL_PORT_USART1, FUNCTION_TELEMETRY_MAVLINK, BAUD_460800);   // link to the master (the CLI cannot set > 115200 here)
    setPortDefaults(SERIAL_PORT_USART2, FUNCTION_GPS, BAUD_115200);                 // GPS connector

    featureConfigSet(FEATURE_GPS);
    gpsConfigMutable()->provider = GPS_UBLOX;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;      // rate (GPS_UBLOX_NAV_RATE_HZ in target.h), messages, SBAS, dynamic model
    gpsConfigMutable()->sbasMode = SBAS_AUTO;                // SBAS on, automatic satellite search

    // DShot300, output only (no telemetry, no bidirectional); motorPwmRate does not apply (one frame per update)
    // Fallback to standard PWM: PWM_TYPE_STANDARD and motorPwmRate = 400 (2.5 ms period, fits the 2000 us max pulse)
    // Fallback if long wires cause trouble: PWM_TYPE_DSHOT150
    motorConfigMutable()->dev.motorPwmProtocol = PWM_TYPE_DSHOT300;
    motorConfigMutable()->mincommand = 1000;
    motorConfigMutable()->maxthrottle = 2000;
}

#endif // USE_TARGET_CONFIG
