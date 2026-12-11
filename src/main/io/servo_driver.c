/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>   // before platform.h: the MAVLink headers include it and sprintf is poisoned afterwards
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_SERVO_DRIVER

#include "common/axis.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/motor.h"
#include "drivers/pwm_output.h"
#include "drivers/serial.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/servos.h"

#include "io/adum_mavlink.h"
#include "io/gps.h"
#include "io/serial.h"
#include "io/servo_driver.h"

#ifdef USE_CLI
#include "cli/cli.h"
#endif

#include "pg/motor.h"
#include "pg/pg_ids.h"

#include "sensors/compass.h"
#include "sensors/sensors.h"

#define SERVO_DRIVER_ONE_SECOND_US      1000000
#define SERVO_DRIVER_MAVLINK_SYSID      1       // not checked on receive, placeholders until the ids are agreed
#define SERVO_DRIVER_MAVLINK_COMPID     1
#define SERVO_DRIVER_PULSE_MIN          500     // the only limits applied to servos
#define SERVO_DRIVER_PULSE_MAX          2500
#define SERVO_DRIVER_PULSE_INVALID      0       // 0 and UINT16_MAX in ADUM_AUX_CHANNELS mean "no value"
#define SERVO_DRIVER_HEADING_MIN_SPEED  300     // mm/s, below this heading_motion is not flagged valid
#define SERVO_DRIVER_DEFAULT_BAUD       BAUD_460800
#define SERVO_DRIVER_MOTOR_TEST_TIMEOUT_MS 200 // MT4: motor test values are held at most this long without a fresh MOTOR_TEST frame

#define SERVO_DRIVER_MOTOR_TEST_LOCKOUT_MS 5000 // MT8: MOTOR_TEST is ignored this long after leaving ARMED/FAILSAFE

#define SERVO_DRIVER_LINK_READY_FRAMES  5       // P1: consecutive valid AUX frames
#define SERVO_DRIVER_LINK_CRC_QUIET_US  1000000 // P1: no CRC error for this long
#define SERVO_DRIVER_CONFIG_QUIET_US    2000000 // P4: no MSP write / motor test for this long
#define SERVO_DRIVER_LOW_RATE_HZ        20      // below this AUX frame rate: warning
#define SERVO_DRIVER_LOW_RATE_TEXT_US   10000000
#define SERVO_DRIVER_PARSER_RESET_US    1000000 // no valid frame for this long: reset the parser, every 1 s
#define SERVO_DRIVER_UART_REINIT_US     2000000 // no valid frame for this long: re-init the UART, every 2 s
#define SERVO_DRIVER_SILENCE_CAP_US     10000000 // cap of the silence measured while no session; must stay > max link timeout (5 s) and > UART re-init time

#define MAVLINK_CHANNEL                 MAVLINK_COMM_0

PG_REGISTER_WITH_RESET_TEMPLATE(servoDriverConfig_t, servoDriverConfig, PG_SERVO_DRIVER_CONFIG, 0);

PG_RESET_TEMPLATE(servoDriverConfig_t, servoDriverConfig,
    .linkTimeoutMs = 500,
    .bootGraceMs = 2000,
);

typedef enum {
    SD_DISARMED = 0,
    SD_ARMED,
    SD_FAILSAFE,
} servoDriverState_e;

// Readiness to arm, reported to the master (HEARTBEAT, STATUSTEXT). It never blocks an ARMED frame: the master decides.
typedef enum {
    NOT_READY_LINK = 0,
    NOT_READY_BOOT_GRACE,
    NOT_READY_MOTOR_CONFIG,
    NOT_READY_CONFIG_ACTIVE,
    READY,
} readiness_e;

static const char *const notReadyText[] = {
    [NOT_READY_LINK]          = "NOT READY: LINK",
    [NOT_READY_BOOT_GRACE]    = "NOT READY: BOOT_GRACE",
    [NOT_READY_MOTOR_CONFIG]  = "NOT READY: MOTOR_CONFIG",
    [NOT_READY_CONFIG_ACTIVE] = "NOT READY: CONFIG_ACTIVE",
};

static serialPort_t *mavlinkPort;
static mavlink_message_t rxMessage;
static mavlink_status_t rxStatus;

static uint16_t motorPulse[SERVO_DRIVER_MOTOR_COUNT];
static servoDriverState_e state;
static bool motorTestActive;                    // MT: the master sends MOTOR_TEST frames while disarmed
static timeUs_t lastMotorTestFrameUs;           // last MOTOR_TEST frame, the test values expire from here
static uint16_t motorTestPulse[SERVO_DRIVER_MOTOR_COUNT];
static bool leftArmedRecorded;                  // MT8: true once the satellite has left ARMED/FAILSAFE
static timeUs_t leftArmedUs;                    // MT8: time of the last transition from ARMED/FAILSAFE to DISARMED
static bool motorTestBlockedReported;           // MT8/MT9: "MOTOR TEST BLOCKED" already sent for this episode
static bool sessionActive;      // link session: valid ADUM_AUX_CHANNELS seen and none missing for longer than the link timeout
static bool prevFrameArmed;     // arming_status of the previous AUX frame of the session
static uint8_t validFrames;     // consecutive valid AUX frames of the session (saturates), cleared by a parse/CRC error
static bool sessionAtLastTick;  // the current session was already active at the last 1 Hz tick
static timeUs_t lastAuxUs;      // last valid ADUM_AUX_CHANNELS, the only frame that refreshes the link timer
static timeUs_t lastCrcErrorUs;
static bool haveCrcError;
static bool bootGraceDone;
static timeUs_t lastConfigActivityUs;
static bool haveConfigActivity;
static bool saveBusy;

static timeUs_t lastTickUs;     // 1 Hz: HEARTBEAT, SYS_STATUS, window statistics
static timeUs_t lastLowRateTextUs;
static bool haveLowRateText;
static timeUs_t lastParserResetUs;
#ifndef SIMULATOR_BUILD
static timeUs_t lastUartResetUs;
#endif

// Counters of SYS_STATUS (wrap at 65535)
static uint16_t errorsComm;     // CRC / parse errors since boot
static uint16_t txDrops;        // frames dropped because the TX buffer was full
static uint16_t clamped;        // values clamped or replaced by "no value" handling
// Window of the last second
static uint16_t winAuxFrames;
static uint16_t winMessages;
static uint16_t winLost;
static bool haveSeq;
static uint8_t lastSeq;

#ifdef USE_SERVO_DRIVER_DIAG
// Diagnostic counters, read over SWD (test/tools/read_diag.py, one "mdw" of the whole struct). Wrap freely.
// Word layout = field order below: identity 0-2, frames 3-6, arm edges and readiness 7-11, mirrors 12-13, transitions 14-19, timing 20-23.
// bootCount: F1 has no no-init RAM section (startup clears .bss), so it is always 1 here.
typedef enum {
    DIAG_CAUSE_NONE = 0,
    DIAG_CAUSE_FIRST_FRAME_ARMED,   // first frame of a session says ARMED
    DIAG_CAUSE_ARMED_FRAME,         // armed frame within a session (arm edge)
    DIAG_CAUSE_DISARM_FRAME,        // frame says DISARMED while armed
    DIAG_CAUSE_LINK_TIMEOUT,        // link timeout while armed -> FAILSAFE
    DIAG_CAUSE_FAILSAFE_RECOVER,    // frame after FAILSAFE
} servoDriverDiagCause_e;

typedef struct {
    uint32_t magic;                 // 0x5D1A6001, set at init
    uint32_t resetCsr;              // RCC->CSR at boot (reset cause)
    uint32_t bootCount;             // always 1 (see above)
    uint32_t auxFrames;             // valid ADUM_AUX_CHANNELS frames
    uint32_t auxArmedFrames;
    uint32_t auxDisarmedFrames;
    uint32_t newSessions;
    uint32_t armEdges;              // observed arm edges (DISARMED -> ARMED within a session)
    uint32_t edgesNotReady;         // arm edges while not ready (armed anyway)
    uint32_t lastNotReadyReason;    // readiness_e at the last such edge
    uint32_t notReadyTextsSent;
    uint32_t notReadyTextsDropped;  // servoDriverSend failed for the NOT READY text
    uint32_t txDrops;               // mirror
    uint32_t parseErrors;           // mirror of errorsComm
    uint32_t stateChanges;
    uint32_t lastFromState;         // servoDriverState_e
    uint32_t lastToState;
    uint32_t lastCause;             // servoDriverDiagCause_e
    uint32_t lastAuxFrameNo;        // auxFrames at the last transition
    uint32_t lastTransitionMs;
    uint32_t maxRxBytesPerCycle;    // bytes read in one servoDriverUpdate call
    uint32_t maxCycleGapUs;         // largest gap between two servoDriverUpdate calls
    uint32_t firstArmedFrameNo;     // auxFrames of the first ARMED frame after a DISARMED one
    uint32_t armedAtFrameNo;        // auxFrames when the state became ARMED
} servoDriverDiag_t;

#define SERVO_DRIVER_DIAG_MAGIC 0x5D1A6001

volatile servoDriverDiag_t servoDriverDiag __attribute__((used));   // not static: findable by name in the ELF

static timeUs_t diagLastUpdateUs;
static bool diagHaveLastUpdate;
static uint32_t diagRxBytesThisCycle;

// Sets the magic, the reset cause and the boot count
static void diagInit(void)
{
    servoDriverDiag.magic = SERVO_DRIVER_DIAG_MAGIC;
#ifdef STM32F10X
    servoDriverDiag.resetCsr = cachedRccCsrValue;
#endif
    servoDriverDiag.bootCount = 1;
}

// Counts one valid AUX frame and detects the first ARMED frame after a DISARMED one
static void diagNoteAuxFrame(bool armedFrame, bool newSession, bool previousFrameArmed)
{
    servoDriverDiag.auxFrames++;
    if (armedFrame) {
        servoDriverDiag.auxArmedFrames++;
    } else {
        servoDriverDiag.auxDisarmedFrames++;
    }
    if (newSession) {
        servoDriverDiag.newSessions++;
    }
    if (armedFrame && !previousFrameArmed) {
        servoDriverDiag.firstArmedFrameNo = servoDriverDiag.auxFrames;
    }
}

// Counts one arm edge and whether the board was ready at that moment
static void diagNoteArmEdge(readiness_e readiness)
{
    servoDriverDiag.armEdges++;
    if (readiness != READY) {
        servoDriverDiag.edgesNotReady++;
        servoDriverDiag.lastNotReadyReason = readiness;
    }
}

// Counts a NOT READY text that was sent or dropped
static void diagNoteNotReadyText(bool sent)
{
    if (sent) {
        servoDriverDiag.notReadyTextsSent++;
    } else {
        servoDriverDiag.notReadyTextsDropped++;
    }
}

// Records the last state transition and its cause
static void diagNoteTransition(servoDriverState_e from, servoDriverState_e to, servoDriverDiagCause_e cause)
{
    servoDriverDiag.stateChanges++;
    servoDriverDiag.lastFromState = from;
    servoDriverDiag.lastToState = to;
    servoDriverDiag.lastCause = cause;
    servoDriverDiag.lastAuxFrameNo = servoDriverDiag.auxFrames;
    servoDriverDiag.lastTransitionMs = millis();
    if (to == SD_ARMED) {
        servoDriverDiag.armedAtFrameNo = servoDriverDiag.auxFrames;
    }
}

// Measures the gap between two update calls
static void diagNoteCycleStart(timeUs_t currentTimeUs)
{
    diagRxBytesThisCycle = 0;
    if (diagHaveLastUpdate) {
        const uint32_t gapUs = (uint32_t)cmpTimeUs(currentTimeUs, diagLastUpdateUs);
        if (gapUs > servoDriverDiag.maxCycleGapUs) {
            servoDriverDiag.maxCycleGapUs = gapUs;
        }
    }
    diagLastUpdateUs = currentTimeUs;
    diagHaveLastUpdate = true;
}

// Counts one received byte
static void diagNoteRxByte(void)
{
    diagRxBytesThisCycle++;
}

// Closes the cycle: max bytes read, and the mirrors of the SYS_STATUS counters
static void diagNoteCycleEnd(uint16_t txDropCount, uint16_t parseErrorCount)
{
    if (diagRxBytesThisCycle > servoDriverDiag.maxRxBytesPerCycle) {
        servoDriverDiag.maxRxBytesPerCycle = diagRxBytesThisCycle;
    }
    servoDriverDiag.txDrops = txDropCount;
    servoDriverDiag.parseErrors = parseErrorCount;
}
#else
typedef int servoDriverDiagCause_e;     // cause is ignored without the diagnostics
enum {
    DIAG_CAUSE_NONE,
    DIAG_CAUSE_FIRST_FRAME_ARMED,
    DIAG_CAUSE_ARMED_FRAME,
    DIAG_CAUSE_DISARM_FRAME,
    DIAG_CAUSE_LINK_TIMEOUT,
    DIAG_CAUSE_FAILSAFE_RECOVER,
};
#define diagInit()
#define diagNoteAuxFrame(armedFrame, newSession, previousFrameArmed)
#define diagNoteArmEdge(readiness)
#define diagNoteNotReadyText(sent) UNUSED(sent)
#define diagNoteTransition(from, to, cause)
#define diagNoteCycleStart(currentTimeUs)
#define diagNoteRxByte()
#define diagNoteCycleEnd(txDropCount, parseErrorCount)
#endif

static bool pulseValid(uint16_t pulseUs)
{
    return pulseUs != SERVO_DRIVER_PULSE_INVALID && pulseUs != UINT16_MAX;
}

// Motors are held at the minimum command (zero throttle) unless armed or in a fresh motor test. Called every task cycle.
// Values are written in the active motor protocol range, converted from microseconds.
static void servoDriverWriteMotors(timeUs_t currentTimeUs)
{
    // Expire the motor test, so a stale flag can never come back
    if (motorTestActive
        && cmpTimeUs(currentTimeUs, lastMotorTestFrameUs) >= SERVO_DRIVER_MOTOR_TEST_TIMEOUT_MS * 1000) {
        motorTestActive = false;
    }
    const bool useMotorTest = (state == SD_DISARMED) && motorTestActive;

    float values[SERVO_DRIVER_MOTOR_COUNT];
    for (int i = 0; i < SERVO_DRIVER_MOTOR_COUNT; i++) {
        if (state == SD_ARMED) {
            values[i] = motorPulse[i];
        } else if (useMotorTest) {
            values[i] = motorTestPulse[i];
        } else {
            values[i] = motorConfig()->mincommand;
        }
        motor[i] = values[i];                       // reported over MSP_MOTOR (USB monitoring), stays in microseconds
    }

    // Convert microseconds to the active protocol's range (identity for PWM and SITL)
    float protocolValues[SERVO_DRIVER_MOTOR_COUNT];
    for (int i = 0; i < SERVO_DRIVER_MOTOR_COUNT; i++) {
        const uint16_t pulseUs = (uint16_t)values[i];
        protocolValues[i] = motorConvertFromExternal(pulseUs);
    }
    motorWriteAll(protocolValues);
}

// Servos always follow the pulse that arrived, whatever the state. No limits apart from the clamp.
static void servoDriverWriteServo(int index, uint16_t pulseUs)
{
    const uint16_t limited = constrain(pulseUs, SERVO_DRIVER_PULSE_MIN, SERVO_DRIVER_PULSE_MAX);
    if (limited != pulseUs) {
        clamped++;
    }
    pwmWriteServo(index, limited);
    servo[index] = limited;                         // reported over MSP_SERVO (USB monitoring)
}

// Sends a frame if the port has room for all of it (never blocks, never sends half a frame). Returns false if dropped.
static bool servoDriverSend(const mavlink_message_t *msg)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(buffer, msg);
    if (!mavlinkPort || serialTxBytesFree(mavlinkPort) < length) {
        txDrops++;
        return false;
    }
    serialWriteBuf(mavlinkPort, buffer, length);
    return true;
}

static bool servoDriverSendStatusText(uint8_t severity, const char *text)
{
    mavlink_message_t msg;
    mavlink_msg_statustext_pack(SERVO_DRIVER_MAVLINK_SYSID, SERVO_DRIVER_MAVLINK_COMPID, &msg, severity, text, 0, 0);
    return servoDriverSend(&msg);
}

// MT8/MT9: true when a MOTOR_TEST frame must be ignored (lockout after ARMED/FAILSAFE, or boot grace)
static bool servoDriverMotorTestBlocked(timeUs_t currentTimeUs)
{
    if (!bootGraceDone) {
        return true;
    }
    if (leftArmedRecorded
        && cmpTimeUs(currentTimeUs, leftArmedUs) < SERVO_DRIVER_MOTOR_TEST_LOCKOUT_MS * 1000) {
        return true;
    }
    return false;
}

// Changes the state; the cause is only recorded by the diagnostics
static void servoDriverSetState(servoDriverState_e newState, servoDriverDiagCause_e cause)
{
    if (newState == state) {
        return;
    }
    diagNoteTransition(state, newState, cause);
    if (newState == SD_DISARMED && (state == SD_ARMED || state == SD_FAILSAFE)) {
        leftArmedRecorded = true;                   // MT8: start of the motor test lockout
        leftArmedUs = micros();
    }
    state = newState;
    motorTestActive = false;                        // every state change ends the motor test
    for (int i = 0; i < SERVO_DRIVER_MOTOR_COUNT; i++) {
        motorPulse[i] = motorConfig()->mincommand;
    }
    // ARMED flag stays set in FAILSAFE (armed intent): the upstream "not while armed" checks keep working
    if (state != SD_DISARMED) {
        ENABLE_ARMING_FLAG(ARMED);
    } else {
        DISABLE_ARMING_FLAG(ARMED);
    }
    // FAILSAFE visible over MSP_STATUS (USB monitoring); the upstream failsafe module is not running here
    if (state == SD_FAILSAFE) {
        ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
    } else {
        DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
    }
}

// Own-health checks P1-P5 (docs/arming_safety.md section 4): the first failing one, or READY
static readiness_e servoDriverReadiness(void)
{
    if (!sessionActive
        || validFrames < SERVO_DRIVER_LINK_READY_FRAMES
        || haveCrcError) {
        return NOT_READY_LINK;
    }
    if (!bootGraceDone) {
        return NOT_READY_BOOT_GRACE;
    }
    if (motorConfig()->dev.motorPwmProtocol == PWM_TYPE_DISABLED || !motorIsEnabled()) {
        return NOT_READY_MOTOR_CONFIG;
    }
    if (
#ifdef USE_CLI
        cliMode ||
#endif
        saveBusy
        || haveConfigActivity) {
        return NOT_READY_CONFIG_ACTIVE;
    }
    return READY;
}

// HEARTBEAT system_status: DISARMED reports readiness (STANDBY ready, UNINIT not ready), ARMED ACTIVE, FAILSAFE CRITICAL
static void servoDriverSendHeartbeat(readiness_e readiness)
{
    uint8_t baseMode = 0;
    uint8_t systemStatus = (readiness == READY) ? MAV_STATE_STANDBY : MAV_STATE_UNINIT;
    if (state == SD_ARMED) {
        baseMode = MAV_MODE_FLAG_SAFETY_ARMED;
        systemStatus = MAV_STATE_ACTIVE;
    } else if (state == SD_FAILSAFE) {
        systemStatus = MAV_STATE_CRITICAL;
    }
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(SERVO_DRIVER_MAVLINK_SYSID, SERVO_DRIVER_MAVLINK_COMPID, &msg,
        MAV_TYPE_GENERIC, MAV_AUTOPILOT_GENERIC, baseMode, 0, systemStatus);
    servoDriverSend(&msg);
}

static void servoDriverSendSysStatus(void)
{
    // lost AUX frames of the last second from sequence gaps, in 0.01 %
    const uint32_t total = (uint32_t)winMessages + winLost;
    const uint16_t dropRate = total ? (uint16_t)((uint32_t)winLost * 10000 / total) : 0;
    mavlink_message_t msg;
    mavlink_msg_sys_status_pack(SERVO_DRIVER_MAVLINK_SYSID, SERVO_DRIVER_MAVLINK_COMPID, &msg,
        0, 0, 0, 0, 0, 0, 0, dropRate, errorsComm, txDrops, clamped, 0, 0, 0, 0, 0);
    servoDriverSend(&msg);
}

// Days since 1970-01-01 of a proleptic Gregorian date (Howard Hinnant's algorithm)
static int32_t daysFromCivil(int32_t year, uint8_t month, uint8_t day)
{
    year -= month <= 2;
    const int32_t era = (year >= 0 ? year : year - 399) / 400;
    const int32_t yearOfEra = year - era * 400;
    const int32_t dayOfYear = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const int32_t dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
    return era * 146097 + dayOfEra - 719468;
}

static void servoDriverSendGpsPvt(const gpsPvt_t *pvt)
{
    const bool fixOk = pvt->flags & 0x01;
    const bool diffCorrections = pvt->flags & 0x02;
    const unsigned carrierSolution = (pvt->flags >> 6) & 0x03;       // 1 float, 2 fixed

    uint8_t fixType = GPS_FIX_TYPE_NO_FIX;                            // also time-only and dead reckoning only
    if (fixOk && pvt->fixType == 2) {
        fixType = GPS_FIX_TYPE_2D_FIX;
    } else if (fixOk && (pvt->fixType == 3 || pvt->fixType == 4)) {
        if (carrierSolution == 2) {
            fixType = GPS_FIX_TYPE_RTK_FIXED;
        } else if (carrierSolution == 1) {
            fixType = GPS_FIX_TYPE_RTK_FLOAT;
        } else if (diffCorrections) {
            fixType = GPS_FIX_TYPE_DGPS;
        } else {
            fixType = GPS_FIX_TYPE_3D_FIX;
        }
    }

    uint8_t flags = 0;
    uint64_t timeUsec = 0;
    if ((pvt->valid & 0x03) == 0x03 && pvt->year >= 1970) {          // validDate and validTime
        const int64_t seconds = (int64_t)daysFromCivil(pvt->year, pvt->month, pvt->day) * 86400
            + pvt->hour * 3600 + pvt->min * 60 + pvt->sec;
        timeUsec = (uint64_t)(seconds * 1000000 + pvt->nano / 1000);
        flags |= ADUM_GPS_PVT_FLAGS_TIME_VALID;
    }
    if (diffCorrections || carrierSolution) {
        flags |= ADUM_GPS_PVT_FLAGS_DIFF_CORRECTIONS;
    }
    if (fixType >= GPS_FIX_TYPE_3D_FIX && pvt->gSpeed >= SERVO_DRIVER_HEADING_MIN_SPEED) {
        flags |= ADUM_GPS_PVT_FLAGS_HEADING_VALID;
    }

    mavlink_message_t msg;
    mavlink_msg_adum_gps_pvt_pack(SERVO_DRIVER_MAVLINK_SYSID, SERVO_DRIVER_MAVLINK_COMPID, &msg,
        timeUsec, pvt->lat, pvt->lon, pvt->hMSL, pvt->height, pvt->velN, pvt->velE, pvt->velD, pvt->headMot,
        pvt->hAcc, pvt->vAcc, pvt->sAcc, pvt->pDOP ? pvt->pDOP : UINT16_MAX, fixType, pvt->numSV, flags,
        0);     // corr_age: 0 = not available
    servoDriverSend(&msg);
}

#ifdef USE_MAG
// Driver output scale of the detected compass, as configured by its driver; 0 for a chip not handled here
static float servoDriverMagLsbPerGauss(void)
{
    switch (detectedSensors[SENSOR_INDEX_MAG]) {
    case MAG_QMC5883:
        return 3000.0f;     // compass_qmc5883l.c: RNG 8 G, 3000 LSB/G (QMC5883L datasheet, field range 8 G)
    case MAG_HMC5883:
        return 1090.0f;     // compass_hmc5883l.c: CRB 0x20 (1.3 Ga), 1090 LSB/Gauss (HMC5883L datasheet, table 9)
    default:
        return 0.0f;
    }
}

// Aligned compass value (mag.magADC, driver LSB) to milligauss
static int16_t servoDriverMagToMilliGauss(float value, float lsbPerGauss)
{
    const float milliGauss = value * 1000.0f / lsbPerGauss;
    return (int16_t)lrintf(constrainf(milliGauss, INT16_MIN, INT16_MAX));
}

// ADUM_MAGNETOMETER: field in the compass chip's own axes (no MAG_*_ALIGN, mag_alignment default), in milligauss;
// calibration offsets are zero. INAV maps the axes to the airframe with align_mag.
static void servoDriverSendMagnetometer(uint32_t sampleTimeMs)
{
    const float lsbPerGauss = servoDriverMagLsbPerGauss();
    if (lsbPerGauss == 0.0f) {
        return;
    }
    mavlink_message_t msg;
    mavlink_msg_adum_magnetometer_pack(SERVO_DRIVER_MAVLINK_SYSID, SERVO_DRIVER_MAVLINK_COMPID, &msg,
        0, sampleTimeMs,
        servoDriverMagToMilliGauss(mag.magADC[X], lsbPerGauss),
        servoDriverMagToMilliGauss(mag.magADC[Y], lsbPerGauss),
        servoDriverMagToMilliGauss(mag.magADC[Z], lsbPerGauss));
    servoDriverSend(&msg);
}
#endif

static void servoDriverHandleAux(const mavlink_message_t *msg, timeUs_t currentTimeUs)
{
    mavlink_adum_aux_channels_t aux;
    mavlink_msg_adum_aux_channels_decode(msg, &aux);
    const bool armedFrame = (aux.arming_status == ADUM_ARMING_STATUS_ARMED);
    const bool motorTestFrame = (aux.arming_status == ADUM_ARMING_STATUS_MOTOR_TEST);
    const servoDriverState_e stateBeforeFrame = state;   // MT5: a MOTOR_TEST frame in ARMED/FAILSAFE only disarms

    const bool newSession = !sessionActive;
    if (newSession) {
        sessionActive = true;
        sessionAtLastTick = false;
        validFrames = 0;
    }
    diagNoteAuxFrame(armedFrame, newSession, prevFrameArmed);
    if (validFrames < UINT8_MAX) {
        validFrames++;
    }
    lastAuxUs = currentTimeUs;
    lastParserResetUs = currentTimeUs;  // recovery resets are measured from the last valid frame
#ifndef SIMULATOR_BUILD
    lastUartResetUs = currentTimeUs;
#endif
    winAuxFrames++;

    switch (state) {
    case SD_DISARMED:
        // The master is primary: every ARMED frame arms, whatever the readiness
        if (armedFrame) {
            if (newSession) {
                // reboot or link recovered while the master was armed
                servoDriverSetState(SD_ARMED, DIAG_CAUSE_FIRST_FRAME_ARMED);
            } else {
                if (!prevFrameArmed) {
                    diagNoteArmEdge(servoDriverReadiness());
                }
                servoDriverSetState(SD_ARMED, DIAG_CAUSE_ARMED_FRAME);
            }
        }
        break;
    case SD_ARMED:
        if (!armedFrame) {
            servoDriverSetState(SD_DISARMED, DIAG_CAUSE_DISARM_FRAME);
        }
        break;
    case SD_FAILSAFE:
        // In-flight recovery: no checks, the master decides
        servoDriverSetState(armedFrame ? SD_ARMED : SD_DISARMED, DIAG_CAUSE_FAILSAFE_RECOVER);
        servoDriverSendStatusText(MAV_SEVERITY_CRITICAL, "FAILSAFE: link restored");
        break;
    }
    prevFrameArmed = armedFrame;

    // Servos 1-5. Servos 6-8 of the message have no output on this board.
    for (int i = 0; i < SERVO_DRIVER_SERVO_COUNT; i++) {
        if (pulseValid(aux.servo[i])) {
            servoDriverWriteServo(i, aux.servo[i]);
        } else {
            clamped++;
        }
    }

    // Motor test: only for MOTOR_TEST frames received while already disarmed; any other frame ends it
    const bool motorTestAllowedState = (stateBeforeFrame == SD_DISARMED && state == SD_DISARMED && motorTestFrame);
    const bool motorTestBlocked = motorTestAllowedState && servoDriverMotorTestBlocked(currentTimeUs);
    if (motorTestBlocked) {
        // MT8/MT9: ignore the frame, motors stay at mincommand; one warning per blocked episode
        motorTestActive = false;
        if (!motorTestBlockedReported) {
            servoDriverSendStatusText(MAV_SEVERITY_WARNING, "MOTOR TEST BLOCKED");
            motorTestBlockedReported = true;
        }
    } else if (motorTestAllowedState) {
        motorTestBlockedReported = false;
        if (!motorTestActive) {
            servoDriverSendStatusText(MAV_SEVERITY_WARNING, "MOTOR TEST");  // MT6: test start
        }
        motorTestActive = true;
        lastMotorTestFrameUs = currentTimeUs;
        for (int i = 0; i < SERVO_DRIVER_MOTOR_COUNT; i++) {
            if (pulseValid(aux.motor[i])) {
                motorTestPulse[i] = constrain(aux.motor[i], motorConfig()->mincommand, motorConfig()->maxthrottle);
                if (motorTestPulse[i] != aux.motor[i]) {
                    clamped++;
                }
            } else {
                motorTestPulse[i] = motorConfig()->mincommand;
                clamped++;
            }
        }
    } else {
        motorTestActive = false;
        motorTestBlockedReported = false;
    }

    // The motor values arrive in the same frame as the arming status, so they are never older than the arm state
    if (state == SD_ARMED) {
        for (int i = 0; i < SERVO_DRIVER_MOTOR_COUNT; i++) {
            if (pulseValid(aux.motor[i])) {
                motorPulse[i] = constrain(aux.motor[i], motorConfig()->mincommand, motorConfig()->maxthrottle);
                if (motorPulse[i] != aux.motor[i]) {
                    clamped++;
                }
            } else {
                motorPulse[i] = motorConfig()->mincommand;
                clamped++;
            }
        }
    }
}

// Sequence gaps count as lost frames (all messages of the master share the sequence counter)
static void servoDriverTrackSequence(uint8_t seq)
{
    if (haveSeq) {
        winLost += (uint8_t)(seq - lastSeq - 1);
    }
    haveSeq = true;
    lastSeq = seq;
    winMessages++;
}

// Clear the "have" flag of each timestamp window once it has expired, so an old timestamp is never compared (int32 wraps at 35.8 min)
static void servoDriverExpireWindows(timeUs_t currentTimeUs)
{
    if (haveCrcError && cmpTimeUs(currentTimeUs, lastCrcErrorUs) >= SERVO_DRIVER_LINK_CRC_QUIET_US) {
        haveCrcError = false;
    }
    if (haveConfigActivity && cmpTimeUs(currentTimeUs, lastConfigActivityUs) >= SERVO_DRIVER_CONFIG_QUIET_US) {
        haveConfigActivity = false;
    }
    if (haveLowRateText && cmpTimeUs(currentTimeUs, lastLowRateTextUs) >= SERVO_DRIVER_LOW_RATE_TEXT_US) {
        haveLowRateText = false;
    }
}

// No valid ADUM_AUX_CHANNELS for the link timeout ends the link session; while armed that is FAILSAFE (it never times out)
static void servoDriverCheckLinkTimeout(timeUs_t currentTimeUs)
{
    if (sessionActive
        && cmpTimeUs(currentTimeUs, lastAuxUs) > (int32_t)servoDriverConfig()->linkTimeoutMs * 1000) {
        sessionActive = false;
        haveSeq = false;
        if (state == SD_ARMED) {
            servoDriverSetState(SD_FAILSAFE, DIAG_CAUSE_LINK_TIMEOUT);
            servoDriverSendStatusText(MAV_SEVERITY_CRITICAL, "FAILSAFE: link lost");
        }
    }
}

static void servoDriverOpenPort(void)
{
    const serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_TELEMETRY_MAVLINK);
    if (portConfig) {
        baudRate_e baudRateIndex = portConfig->telemetry_baudrateIndex;
        if (baudRateIndex == BAUD_AUTO) {
            baudRateIndex = SERVO_DRIVER_DEFAULT_BAUD;
        }
        mavlinkPort = openSerialPort(portConfig->identifier, FUNCTION_TELEMETRY_MAVLINK, NULL, NULL,
            baudRates[baudRateIndex], MODE_RXTX, SERIAL_NOT_INVERTED);
    }
}

// Link recovery: reset the parser every 1 s and re-init the UART every 2 s while no valid frame arrives
static void servoDriverRecoverLink(timeUs_t currentTimeUs)
{
    if (!sessionActive && cmpTimeUs(currentTimeUs, lastAuxUs) > SERVO_DRIVER_SILENCE_CAP_US) {
        // keep the silence far below 2^31 us (35.8 min): the cap exceeds every recovery interval
        lastAuxUs = currentTimeUs - SERVO_DRIVER_SILENCE_CAP_US;
    }
    const int32_t silentUs = cmpTimeUs(currentTimeUs, lastAuxUs);
    if (silentUs >= SERVO_DRIVER_PARSER_RESET_US && cmpTimeUs(currentTimeUs, lastParserResetUs) >= SERVO_DRIVER_PARSER_RESET_US) {
        lastParserResetUs = currentTimeUs;
        mavlink_reset_channel_status(MAVLINK_CHANNEL);
    }
#ifndef SIMULATOR_BUILD
    // ASSUMPTION: on SITL the serial port is a TCP socket, re-opening it is not meaningful: the parser reset is enough there
    if (silentUs >= SERVO_DRIVER_UART_REINIT_US && cmpTimeUs(currentTimeUs, lastUartResetUs) >= SERVO_DRIVER_UART_REINIT_US) {
        lastUartResetUs = currentTimeUs;
        if (mavlinkPort) {
            closeSerialPort(mavlinkPort);
            mavlinkPort = NULL;
        }
        servoDriverOpenPort();
    }
#endif
}

#ifdef STM32F10X
// Independent watchdog, 250 ms nominal (LSI 40 kHz +-50 %: real timeout 170-500 ms): prescaler /32 -> 1250 Hz, reload 312
static void servoDriverWatchdogStart(void)
{
    IWDG->KR = 0x5555;      // unlock PR / RLR
    IWDG->PR = 3;
    IWDG->RLR = 312;
    IWDG->KR = 0xAAAA;
    IWDG->KR = 0xCCCC;      // start, cannot be stopped
}

void servoDriverWatchdogFeed(void)
{
    IWDG->KR = 0xAAAA;
}
#else
void servoDriverWatchdogFeed(void)
{
}
#endif

void servoDriverInit(void)
{
    diagInit();
    servoDriverOpenPort();

    // Until the first frame arrives: servos in the middle, motors at zero throttle
    for (int i = 0; i < SERVO_DRIVER_SERVO_COUNT; i++) {
        servoDriverWriteServo(i, servoConfig()->dev.servoCenterPulse);
    }
    motorEnable();
    servoDriverWriteMotors(micros());
#ifdef STM32F10X
    servoDriverWatchdogStart();
#endif
}

void servoDriverUpdate(timeUs_t currentTimeUs)
{
    servoDriverWatchdogFeed();
    diagNoteCycleStart(currentTimeUs);

    if (!bootGraceDone && currentTimeUs / 1000 >= servoDriverConfig()->bootGraceMs) {
        bootGraceDone = true;
    }

    // Expire the timestamp windows first: the use sites below test the flags only
    servoDriverExpireWindows(currentTimeUs);

    // Failsafe check first, so that the HEARTBEAT of this cycle shows the state
    servoDriverCheckLinkTimeout(currentTimeUs);

    if (mavlinkPort) {
        mavlink_status_t *channelStatus = mavlink_get_channel_status(MAVLINK_CHANNEL);
        while (serialRxBytesWaiting(mavlinkPort)) {
            const uint8_t c = serialRead(mavlinkPort);
            diagNoteRxByte();
            const uint8_t result = mavlink_parse_char(MAVLINK_CHANNEL, c, &rxMessage, &rxStatus);
            // parse errors of this call: counted inside the frame parser (copied to rxStatus) and bad CRC (added by mavlink_parse_char)
            const uint16_t frameErrors = rxStatus.packet_rx_drop_count;
            const uint16_t crcErrors = channelStatus->parse_error;
            channelStatus->parse_error = 0;
            // a message id unknown to the dialect always fails the CRC (no crc_extra): counted in errorsComm, but not a link error
            const bool unknownMessage = crcErrors
                && mavlink_get_msg_entry(mavlink_get_channel_buffer(MAVLINK_CHANNEL)->msgid) == NULL;
            const uint16_t countedErrors = frameErrors + crcErrors;
            const uint16_t linkErrors = frameErrors + (unknownMessage ? 0 : crcErrors);
            errorsComm += countedErrors;
            if (linkErrors) {
                // only real errors break the link readiness
                haveCrcError = true;
                lastCrcErrorUs = currentTimeUs;
                validFrames = 0;
            }
            if (result == MAVLINK_FRAMING_OK) {
                servoDriverTrackSequence(rxMessage.seq);
                if (rxMessage.msgid == MAVLINK_MSG_ID_ADUM_AUX_CHANNELS) {
                    servoDriverHandleAux(&rxMessage, currentTimeUs);
                }
                // incoming HEARTBEAT and other messages are otherwise ignored
            }
        }
        // a frame that arrives after a longer gap is the first of a new session: handled above, the timeout check ran before
    }

    diagNoteCycleEnd(txDrops, errorsComm);

    servoDriverRecoverLink(currentTimeUs);

    // Motor output on every cycle in every state: the ESCs always see a continuous pulse train
    servoDriverWriteMotors(currentTimeUs);

    if (mavlinkPort) {
        const int32_t sinceTickUs = cmpTimeUs(currentTimeUs, lastTickUs);
        // negative: lastTickUs is older than 2^31 us (it is never in the future)
        if (sinceTickUs >= SERVO_DRIVER_ONE_SECOND_US || sinceTickUs < 0) {
            // low frame rate: only for a session that was already active during the whole window
            if (sessionActive && sessionAtLastTick && winAuxFrames < SERVO_DRIVER_LOW_RATE_HZ
                && !haveLowRateText) {
                haveLowRateText = true;
                lastLowRateTextUs = currentTimeUs;
                servoDriverSendStatusText(MAV_SEVERITY_WARNING, "LINK: low frame rate");
            }
            lastTickUs = currentTimeUs;
            sessionAtLastTick = sessionActive;
            const readiness_e readiness = servoDriverReadiness();
            servoDriverSendHeartbeat(readiness);
            if (state == SD_DISARMED && readiness != READY) {
                const bool textSent = servoDriverSendStatusText(MAV_SEVERITY_WARNING, notReadyText[readiness]);
                diagNoteNotReadyText(textSent);
            }
            if (state == SD_DISARMED && motorTestActive) {
                servoDriverSendStatusText(MAV_SEVERITY_WARNING, "MOTOR TEST");  // MT6: repeat at 1 Hz
            }
            servoDriverSendSysStatus();
            winAuxFrames = 0;
            winMessages = 0;
            winLost = 0;
        }

        gpsPvt_t pvt;
        if (gpsGetNewPvt(&pvt)) {
            servoDriverSendGpsPvt(&pvt);
        }

#ifdef USE_MAG
        uint32_t magSampleTimeMs;
        if (compassGetNewSample(&magSampleTimeMs)) {    // one frame per compass sample (compass task, 10 Hz)
            servoDriverSendMagnetometer(magSampleTimeMs);
        }
#endif
    }
}

bool servoDriverIsArmed(void)
{
    return state == SD_ARMED;
}

bool servoDriverConfigLocked(void)
{
    return state != SD_DISARMED;
}

void servoDriverNoteConfigActivity(void)
{
    lastConfigActivityUs = micros();
    haveConfigActivity = true;
}

void servoDriverSetSaveBusy(bool busy)
{
    saveBusy = busy;
}

#endif // USE_SERVO_DRIVER
