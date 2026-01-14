/*
 * Configure serial port to parse pi-messages and provide facilities to send
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if defined(USE_TELEMETRY_PI)

#include "common/maths.h"
#include "common/axis.h"
#include "common/color.h"
#include "common/utils.h"

#include "config/feature.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/sensor.h"
#include "drivers/time.h"
#include "drivers/light_led.h"

#include "config/config.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/position.h"
#include "flight/indi.h"

#include "io/serial.h"
#include "io/gimbal.h"
#include "io/gps.h"
#include "io/ledstrip.h"

#include "rx/rx.h"

#include "sensors/sensors.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/barometer.h"
#include "sensors/boardalignment.h"
#include "sensors/battery.h"

#include "telemetry/telemetry.h"
#include "telemetry/pi.h"
#include "pi-protocol.h"
#include "pi-messages.h"

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"

#include "fc/core.h"
#include "fc/runtime_config.h"

#ifdef USE_CLI_DEBUG_PRINT
#include "cli/cli_debug_print.h"
#endif

#define TELEMETRY_PI_INITIAL_PORT_MODE MODE_RXTX
#define TELEMETRY_PI_MAXRATE 50
#define TELEMETRY_PI_DELAY ((1000 * 1000) / TELEMETRY_PI_MAXRATE)

static serialPort_t *piPort = NULL;
static const serialPortConfig_t *portConfig;

static bool piTelemetryEnabled =  false;
static portSharing_e piPortSharing;

// NEW: store last z from OFFBOARD_POSE (if you still need it)
float lastOffboardZ = 0.0f;

// New variable for offboardmode (RX from Jetson)
uint8_t eagle_active_offboard = 0;
float eagle_throttle_d      = 0.0f;
float eagle_wx_d      = 0.0f;
float eagle_wy_d      = 0.0f;
float eagle_wz_d      = 0.0f;
fp_quaternion_t eagle_att_sp = {
    .w = 1.0f,
    .x = 0.0f,
    .y = 0.0f,
    .z = 0.0f,
};

// static variables arm from code 
static uint8_t last_active_offboard = 0;

// wrapper for serialWrite
static void serialWriter(uint8_t byte) { serialWrite(piPort, byte); }

void freePiTelemetryPort(void)
{
    closeSerialPort(piPort);
    piPort = NULL;
    piTelemetryEnabled = false;
}

void initPiTelemetry(void)
{
    portConfig = findSerialPortConfig(FUNCTION_TELEMETRY_PI);
    piPortSharing = determinePortSharing(portConfig, FUNCTION_TELEMETRY_PI);
}

#define BLINK_ONCE delay(500); LED1_ON; delay(100); LED1_OFF; delay(100)

void configurePiTelemetryPort(void)
{
    if (!portConfig) {
        return;
    }

    baudRate_e baudRateIndex = portConfig->telemetry_baudrateIndex;
    if (baudRateIndex == BAUD_AUTO) {
        baudRateIndex = BAUD_921600;
    }

    piPort = openSerialPort(
        portConfig->identifier,
        FUNCTION_TELEMETRY_PI,
        NULL,
        NULL,
        baudRates[baudRateIndex],
        TELEMETRY_PI_INITIAL_PORT_MODE,
        SERIAL_NOT_INVERTED
    );

    if (!piPort) {
        return;
    }

    piTelemetryEnabled = true;
}

void checkPiTelemetryState(void)
{
    if (portConfig && telemetryCheckRxPortShared(portConfig, rxRuntimeState.serialrxProvider)) {
        if (!piTelemetryEnabled && telemetrySharedPort != NULL) {
            piPort = telemetrySharedPort;
            piTelemetryEnabled = true;
        }
    } else {
        bool newTelemetryEnabledValue = telemetryDetermineEnabledState(piPortSharing);

        if (newTelemetryEnabledValue == piTelemetryEnabled) {
            return;
        }

        if (newTelemetryEnabledValue)
            configurePiTelemetryPort();
        else
            freePiTelemetryPort();
    }
}

/* ===================== TX: EAGLE_RC_ATTITUDE ===================== */

void piSendEagleRcAttitude(void)
{
#if (PI_MODE & PI_TX) && (PI_MSG_EAGLE_RC_ATTITUDE_MODE & PI_TX)
    // global TX struct should be declared in pi-messages.[h,c]
    // e.g. extern pi_EAGLE_RC_ATTITUDE_t piMsgEagleRcAttitudeTx;
    // and we just use it here like piMsgImuTx in your example.
    piMsgEagleRcAttitudeTx.time_us    = micros();

    // Read INDI setpoints directly from indiRun
    piMsgEagleRcAttitudeTx.throttle_d = indiRun.spfSpBody.V.Z;

    // Attitude setpoints
    piMsgEagleRcAttitudeTx.qw_d = indiRun.attSpNed.w;
    piMsgEagleRcAttitudeTx.qx_d = indiRun.attSpNed.x;
    piMsgEagleRcAttitudeTx.qy_d = indiRun.attSpNed.y;
    piMsgEagleRcAttitudeTx.qz_d = indiRun.attSpNed.z;

     // Angular velocities setpoints
    piMsgEagleRcAttitudeTx.wx_d = indiRun.rateSpBodyCommanded.V.X;
    piMsgEagleRcAttitudeTx.wy_d = indiRun.rateSpBodyCommanded.V.Y;
    piMsgEagleRcAttitudeTx.wz_d = indiRun.rateSpBodyCommanded.V.Z;

    piSendMsg(&piMsgEagleRcAttitudeTx, &serialWriter);
#endif
}

/* ===================== TX: EAGLE_STATES ===================== */

void piSendEagleStates(void)
{
#if (PI_MODE & PI_TX) && (PI_MSG_EAGLE_STATES_MODE & PI_TX)
    piMsgEagleStatesTx.time_us = micros();

    // linear acceleration in body frame [m/s^2], same scaling as IMU msg
    piMsgEagleStatesTx.ax = GRAVITYf * ((float)acc.accADC[0]) / ((float)acc.dev.acc_1G);
    piMsgEagleStatesTx.ay = GRAVITYf * ((float)acc.accADC[1]) / ((float)acc.dev.acc_1G);
    piMsgEagleStatesTx.az = GRAVITYf * ((float)acc.accADC[2]) / ((float)acc.dev.acc_1G);
  
    // Linear acceleration in body frame filtered
    piMsgEagleStatesTx.ax_filtered = indiRun.spf_fs.V.X;
    piMsgEagleStatesTx.ay_filtered = indiRun.spf_fs.V.Y;
    piMsgEagleStatesTx.az_filtered = indiRun.spf_fs.V.Z;

    // angular velocity in body frame [rad/s]
    piMsgEagleStatesTx.wx = DEGREES_TO_RADIANS(gyro.gyroADCf[0]);
    piMsgEagleStatesTx.wy = DEGREES_TO_RADIANS(gyro.gyroADCf[1]);
    piMsgEagleStatesTx.wz = DEGREES_TO_RADIANS(gyro.gyroADCf[2]);

    // angular acceleration in body frame [rad/s^2]
    piMsgEagleStatesTx.wx_dot_filtered = indiRun.rateDot_fs.V.X;
    piMsgEagleStatesTx.wy_dot_filtered = indiRun.rateDot_fs.V.Y;
    piMsgEagleStatesTx.wz_dot_filtered = indiRun.rateDot_fs.V.Z;

    // attitude quaternion (NED frame, same as used in INDI)
    fp_quaternion_t attEstNed;
    getAttitudeQuaternion(&attEstNed);

    piMsgEagleStatesTx.qw = attEstNed.w;
    piMsgEagleStatesTx.qx = attEstNed.x;
    piMsgEagleStatesTx.qy = attEstNed.y;
    piMsgEagleStatesTx.qz = attEstNed.z;
    
    // Motor RPM
    piMsgEagleStatesTx.motor_0 = indiRun.omega_fs[0];
    piMsgEagleStatesTx.motor_1 = indiRun.omega_fs[1];
    piMsgEagleStatesTx.motor_2 = indiRun.omega_fs[2];
    piMsgEagleStatesTx.motor_3 = indiRun.omega_fs[3];

    // Aux variable sanity some issues related to the last value of the message
    piMsgEagleStatesTx.aux = 0.0f;

    piSendMsg(&piMsgEagleStatesTx, &serialWriter);
#endif
}

/* ===================== TELEMETRY MAIN LOOP ===================== */

void processPiTelemetry(void)
{
    // same style as piSendIMU example
    piSendEagleStates();
    piSendEagleRcAttitude();
}

pi_parse_states_t p_telem;

/* -------- handler for received PI messages -------- */
static void processNewMessage(uint8_t msgId)
{
    switch (msgId) {

#if (PI_MSG_EAGLE_OFFBOARD_ATTITUDE_MODE & PI_RX)
    case PI_MSG_EAGLE_OFFBOARD_ATTITUDE_ID: {
        extern pi_EAGLE_OFFBOARD_ATTITUDE_t *piMsgEagleOffboardAttitudeRx;
        if (piMsgEagleOffboardAttitudeRx) {

            eagle_active_offboard = piMsgEagleOffboardAttitudeRx->active_offboard;

            // Set Desired Force Z
            eagle_throttle_d      = piMsgEagleOffboardAttitudeRx->throttle_d;

            // Set Desired Angular velocity
            eagle_wx_d      = piMsgEagleOffboardAttitudeRx->wx_d;
            eagle_wy_d      = piMsgEagleOffboardAttitudeRx->wy_d;
            eagle_wz_d      = piMsgEagleOffboardAttitudeRx->wz_d;

            // Set Desiired Attitude
            eagle_att_sp.w = piMsgEagleOffboardAttitudeRx->qw_d;
            eagle_att_sp.x = piMsgEagleOffboardAttitudeRx->qx_d;
            eagle_att_sp.y = piMsgEagleOffboardAttitudeRx->qy_d;
            eagle_att_sp.z = piMsgEagleOffboardAttitudeRx->qz_d;

            //if (eagle_active_offboard && !last_active_offboard) {
            //    LED1_ON;
            //}
            //
            //if (!eagle_active_offboard && last_active_offboard) {
            //    // falling edge: drop virtual RX and disarm once
            //    LED1_OFF;
            //    }
            last_active_offboard = eagle_active_offboard;

        }
        break;
    }
#endif

    default:
        break;
    }
}

void processPiUplink(void)
{
#ifdef PI_BETAFLIGHT_DEBUG
    static unsigned int i = 0;
    if (++i > 3) {
        i = 0;
        LED1_TOGGLE;
        cliPrintLinef("%10d", piStats[PI_PARSE_INVOKE]);
    }
#endif
    if (!piPort) {
        return;
    }

    while (serialRxBytesWaiting(piPort)) {
        uint8_t msgId = piParse(&p_telem, serialRead(piPort));
        if (msgId != PI_MSG_NONE_ID) {
            processNewMessage(msgId);
        }
    }
}

void handlePiTelemetry(void)
{
    if (!piTelemetryEnabled) {
        return;
    }

    if (!piPort) {
        return;
    }

    processPiTelemetry();
    processPiUplink();
}

#endif // USE_TELEMETRY_PI
