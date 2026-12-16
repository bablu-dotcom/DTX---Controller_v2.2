#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_idf_version.h>
#include <LittleFS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <MAVLink.h>

#include <cmath>
#include <cstdint>
#include <cstring>

// ============================================================================
// DTX CONTROLLER - ESP32-S3 Non-Blocking RF-to-MAVLink Transceiver Bridge
// ============================================================================

namespace {

// Wi-Fi SoftAP Configuration
constexpr char AP_SSID[] = "DTX_CONTROLLER_LINK";
constexpr char AP_PASS[] = "dtx12345";
constexpr uint8_t AP_CHANNEL = 1;
constexpr uint8_t AP_MAX_CLIENTS = 1;

// UART1 -> Radiolink MiniPix TELEM2 (Seeed XIAO ESP32-S3: D7=GPIO44 RX, D6=GPIO43 TX)
constexpr int UART_RX_PIN = 44;
constexpr int UART_TX_PIN = 43;
constexpr uint32_t UART_BAUD_PRIMARY   = 115200;
constexpr uint32_t UART_BAUD_SECONDARY = 57600;
constexpr size_t UART_RX_BUF_SIZE = 1024;
constexpr int64_t AUTOBAUD_PROBE_US = 3000000; // 3 s non-blocking probe before lock

// MAVLink Identity & Timing
constexpr uint8_t GCS_SYS_ID = 255;
constexpr uint8_t GCS_COMP_ID = MAV_COMP_ID_MISSIONPLANNER;
constexpr int64_t RC_OVERRIDE_INTERVAL_US = 20000;     // 50 Hz
constexpr int64_t GUIDED_VEL_INTERVAL_US  = 50000;     // 20 Hz GUIDED velocity target
constexpr int64_t HEARTBEAT_INTERVAL_US   = 1000000;   // 1 Hz
constexpr int64_t STREAM_REQ_INTERVAL_US  = 5000000;   // 0.2 Hz refresh
constexpr int64_t RC_FAILSAFE_TIMEOUT_US  = 250000;    // 250 ms: Stage 1 neutral hold
constexpr int64_t WIFI_RTL_TIMEOUT_US     = 2500000;   // 2.5 s: Stage 2 Auto-RTL when armed
constexpr int64_t RTL_RETRY_INTERVAL_US   = 2000000;   // Retry RTL every 2 s until FC confirms
constexpr int64_t FC_LINK_TIMEOUT_US      = 2500000;   // 2.5 s
constexpr int64_t TAKEOFF_PENDING_TIMEOUT_US = 2500000;// 2.5 s arm wait before NAV_TAKEOFF
constexpr int64_t TAKEOFF_HOLD_TIMEOUT_US = 6000000;   // 6.0 s guard so velocity cmds don't cancel climb
constexpr int32_t TAKEOFF_DONE_ALT_MM     = 1600;      // 1.6 m (~80% of 2.0 m takeoff alt)
constexpr int32_t STICK_DEADBAND_US       = 25;        // +-25 us center deadband for zero-drift hover
constexpr float   MAX_GUIDED_VEL_XY_MPS   = 5.0f;      // Full-deflection horizontal speed (SPORT)
constexpr float   MAX_GUIDED_VEL_Z_MPS    = 2.0f;      // Full-deflection climb/descent speed (SPORT)
constexpr float   MAX_GUIDED_YAW_RATE_RPS = 1.5708f;   // Full-deflection yaw rate (~90 deg/s, SPORT)
constexpr uint32_t WS_TELEM_PERIOD_MS     = 100;       // 10 Hz
constexpr uint32_t WDT_TIMEOUT_SEC        = 3;

// Binary Protocol Constants
constexpr size_t WS_RC_FRAME_LEN    = 11;
constexpr size_t WS_TELEM_FRAME_LEN = 14;
constexpr size_t WS_PING_FRAME_LEN  = 5;
constexpr uint8_t WS_PING_MAGIC     = 0xAA;
constexpr uint8_t WS_LOG_MAGIC_0    = 0xBB;
constexpr uint8_t WS_LOG_MAGIC_1    = 0x55;
constexpr size_t LOG_RING_CAP       = 16;
constexpr size_t LOG_TEXT_MAX       = 56;
constexpr size_t LOG_MIN_TEXT_PAD   = 13; // Ensures log WS frame >= 16 bytes (never 5 or 14)

// Command IDs (Uplink Byte 10)
enum DtxCommand : uint8_t {
    CMD_NONE         = 0,
    CMD_ARM          = 1,
    CMD_DISARM       = 2,
    CMD_TAKEOFF      = 3,
    CMD_LAND         = 4,
    CMD_ALT_HOLD     = 5,
    CMD_POS_HOLD     = 6,
    CMD_LOITER       = 7,
    CMD_RTL          = 8,
    CMD_SERVO_OPEN   = 9,
    CMD_SERVO_CLOSE  = 10,
    CMD_GUIDED       = 11,
    CMD_FORCE_DISARM = 12,
    CMD_CAL_ON       = 13,
    CMD_CAL_OFF      = 14
};

// Static Command Ring Buffer
constexpr size_t CMD_QUEUE_CAP = 16;

struct SharedRcState {
    uint16_t roll       = 1500;
    uint16_t pitch      = 1500;
    uint16_t throttle   = 1000;
    uint16_t yaw        = 1500;
    uint16_t auxPwm     = 1000;
    int64_t  lastRxUs       = 0;
    bool     hasPacket      = false;
    bool     failsafe       = true;
    bool     wsDisconnected = false;
    bool     rtlTriggered   = false;
    uint8_t  rtlRetries     = 0;
    int64_t  lastRtlSendUs  = 0;
    uint8_t  cmdRing[CMD_QUEUE_CAP] = {};
    uint8_t  cmdHead    = 0;
    uint8_t  cmdTail    = 0;
};

struct SharedTelemetry {
    float    rollRad    = 0.0f;
    float    pitchRad   = 0.0f;
    float    yawRad     = 0.0f;
    int32_t  relAltMm   = 0;
    uint16_t voltageMv  = 0;
    uint8_t  sats       = 0;
    uint8_t  fixType    = 0;
    uint8_t  baseMode   = 0;
    uint32_t customMode = 0;
    bool     armed      = false;
    int64_t  lastFcHbUs = 0;
    uint8_t  fcSysId    = 1;
    uint8_t  fcCompId   = MAV_COMP_ID_AUTOPILOT1;
};

struct LogEntry {
    uint8_t severity = 6;
    uint8_t len      = 0;
    char    text[LOG_TEXT_MAX] = {};
};

portMUX_TYPE g_stateMux = portMUX_INITIALIZER_UNLOCKED;
SharedRcState g_rc;
SharedTelemetry g_telem;
LogEntry g_logRing[LOG_RING_CAP];
uint8_t g_logHead = 0;
uint8_t g_logTail = 0;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Pre-allocated static TX/RX buffers (zero dynamic heap fragmentation in loops)
uint8_t g_mavTxBuf[MAVLINK_MAX_PACKET_LEN];
uint8_t g_wsTelemBuf[WS_TELEM_FRAME_LEN];
uint8_t g_wsLogBuf[3 + LOG_TEXT_MAX];
mavlink_message_t g_mavRxMsg;
mavlink_status_t  g_mavRxStatus;

inline uint16_t clampPwm(uint16_t val) {
    if (val < 1000) return 1000;
    if (val > 2000) return 2000;
    return val;
}

inline uint16_t readU16LE(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline void writeU16LE(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

inline void writeI16LE(uint8_t* p, int16_t v) {
    writeU16LE(p, static_cast<uint16_t>(v));
}

inline int16_t radToMilliradClamped(float rad) {
    if (!std::isfinite(rad)) return 0;
    const float mrad = rad * 1000.0f;
    if (mrad > 32000.0f) return 32000;
    if (mrad < -32000.0f) return -32000;
    return static_cast<int16_t>(lroundf(mrad));
}

void pushCommandLocked(uint8_t cmdId) {
    if (cmdId == CMD_NONE || cmdId > CMD_CAL_OFF) return;
    const uint8_t nextHead = static_cast<uint8_t>((g_rc.cmdHead + 1) % CMD_QUEUE_CAP);
    if (nextHead != g_rc.cmdTail) {
        g_rc.cmdRing[g_rc.cmdHead] = cmdId;
        g_rc.cmdHead = nextHead;
    }
}

void pushLogMessage(uint8_t severity, const char* msgText, size_t maxChars) {
    if (msgText == nullptr || maxChars == 0) return;
    size_t len = strnlen(msgText, maxChars);
    if (len == 0) return;
    if (len >= LOG_TEXT_MAX) len = LOG_TEXT_MAX - 1;

    portENTER_CRITICAL(&g_stateMux);
    LogEntry& slot = g_logRing[g_logHead];
    slot.severity = severity;
    slot.len = static_cast<uint8_t>(len);
    memcpy(slot.text, msgText, len);
    slot.text[len] = '\0';
    g_logHead = static_cast<uint8_t>((g_logHead + 1) % LOG_RING_CAP);
    if (g_logHead == g_logTail) {
        // Drop oldest if buffer is full
        g_logTail = static_cast<uint8_t>((g_logTail + 1) % LOG_RING_CAP);
    }
    portEXIT_CRITICAL(&g_stateMux);
}

bool popLogMessage(LogEntry& outEntry) {
    bool found = false;
    portENTER_CRITICAL(&g_stateMux);
    if (g_logTail != g_logHead) {
        outEntry = g_logRing[g_logTail];
        g_logTail = static_cast<uint8_t>((g_logTail + 1) % LOG_RING_CAP);
        found = true;
    }
    portEXIT_CRITICAL(&g_stateMux);
    return found;
}

bool popCommand(uint8_t& outCmd) {
    bool found = false;
    portENTER_CRITICAL(&g_stateMux);
    if (g_rc.cmdTail != g_rc.cmdHead) {
        outCmd = g_rc.cmdRing[g_rc.cmdTail];
        g_rc.cmdTail = static_cast<uint8_t>((g_rc.cmdTail + 1) % CMD_QUEUE_CAP);
        found = true;
    }
    portEXIT_CRITICAL(&g_stateMux);
    return found;
}

inline void sendMavlinkMessage(const mavlink_message_t& msg) {
    const uint16_t len = mavlink_msg_to_send_buffer(g_mavTxBuf, &msg);
    Serial1.write(g_mavTxBuf, len);
}

void sendGcsHeartbeat() {
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(
        GCS_SYS_ID,
        GCS_COMP_ID,
        &msg,
        MAV_TYPE_GCS,
        MAV_AUTOPILOT_INVALID,
        MAV_MODE_MANUAL_ARMED,
        0,
        MAV_STATE_ACTIVE
    );
    sendMavlinkMessage(msg);
}

void sendCommandLong(uint8_t targetSys, uint8_t targetComp, uint16_t command,
                     float p1, float p2, float p3, float p4,
                     float p5, float p6, float p7) {
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(
        GCS_SYS_ID, GCS_COMP_ID, &msg,
        targetSys, targetComp,
        command, 0,
        p1, p2, p3, p4, p5, p6, p7
    );
    sendMavlinkMessage(msg);
}

void requestTelemetryStreams(uint8_t targetSys, uint8_t targetComp) {
    mavlink_message_t msg;
    mavlink_msg_request_data_stream_pack(
        GCS_SYS_ID, GCS_COMP_ID, &msg,
        targetSys, targetComp,
        MAV_DATA_STREAM_EXTENDED_STATUS, 10, 1
    );
    sendMavlinkMessage(msg);

    mavlink_msg_request_data_stream_pack(
        GCS_SYS_ID, GCS_COMP_ID, &msg,
        targetSys, targetComp,
        MAV_DATA_STREAM_EXTRA1, 10, 1
    );
    sendMavlinkMessage(msg);

    mavlink_msg_request_data_stream_pack(
        GCS_SYS_ID, GCS_COMP_ID, &msg,
        targetSys, targetComp,
        MAV_DATA_STREAM_POSITION, 5, 1
    );
    sendMavlinkMessage(msg);

    // Explicit MAVLink 2 message intervals (100,000 us = 10 Hz) for TELEM2
    sendCommandLong(targetSys, targetComp, MAV_CMD_SET_MESSAGE_INTERVAL,
                    static_cast<float>(MAVLINK_MSG_ID_SYS_STATUS), 100000.0f, 0, 0, 0, 0, 0);
    sendCommandLong(targetSys, targetComp, MAV_CMD_SET_MESSAGE_INTERVAL,
                    static_cast<float>(MAVLINK_MSG_ID_GPS_RAW_INT), 100000.0f, 0, 0, 0, 0, 0);
    sendCommandLong(targetSys, targetComp, MAV_CMD_SET_MESSAGE_INTERVAL,
                    static_cast<float>(MAVLINK_MSG_ID_ATTITUDE), 100000.0f, 0, 0, 0, 0, 0);
    sendCommandLong(targetSys, targetComp, MAV_CMD_SET_MESSAGE_INTERVAL,
                    static_cast<float>(MAVLINK_MSG_ID_GLOBAL_POSITION_INT), 100000.0f, 0, 0, 0, 0, 0);
}

void sendArduCopterMode(uint8_t targetSys, uint32_t customMode) {
    mavlink_message_t msg;
    mavlink_msg_set_mode_pack(
        GCS_SYS_ID, GCS_COMP_ID, &msg,
        targetSys, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, customMode
    );
    sendMavlinkMessage(msg);
}

inline float stickPwmToNorm(uint16_t pwm) {
    const int32_t delta = static_cast<int32_t>(pwm) - 1500;
    const int32_t absDelta = (delta >= 0) ? delta : -delta;
    if (absDelta <= STICK_DEADBAND_US) {
        return 0.0f;
    }
    float mag;
    if (absDelta < 100) {
        // Smooth ramp from 0.0 at deadband (25 us) to exact linear scale (0.20 at 100 us)
        mag = (static_cast<float>(absDelta - STICK_DEADBAND_US) / 75.0f) * 0.20f;
    } else {
        // Exact 40%=2.0 m/s (SLOW), 70%=3.5 m/s (NORMAL), 100%=5.0 m/s (SPORT)
        mag = static_cast<float>(absDelta) / 500.0f;
    }
    if (mag > 1.0f) mag = 1.0f;
    return (delta >= 0) ? mag : -mag;
}

void sendGuidedVelocity(uint8_t targetSys, uint8_t targetComp,
                        uint16_t rollPwm, uint16_t pitchPwm,
                        uint16_t throttlePwm, uint16_t yawPwm) {
    const float vx      =  stickPwmToNorm(pitchPwm)    * MAX_GUIDED_VEL_XY_MPS;
    const float vy      =  stickPwmToNorm(rollPwm)     * MAX_GUIDED_VEL_XY_MPS;
    const float vz      = -stickPwmToNorm(throttlePwm) * MAX_GUIDED_VEL_Z_MPS;
    const float yawRate =  stickPwmToNorm(yawPwm)      * MAX_GUIDED_YAW_RATE_RPS;

    constexpr uint16_t typeMask =
        POSITION_TARGET_TYPEMASK_X_IGNORE  |
        POSITION_TARGET_TYPEMASK_Y_IGNORE  |
        POSITION_TARGET_TYPEMASK_Z_IGNORE  |
        POSITION_TARGET_TYPEMASK_AX_IGNORE |
        POSITION_TARGET_TYPEMASK_AY_IGNORE |
        POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        POSITION_TARGET_TYPEMASK_YAW_IGNORE;

    mavlink_message_t msg;
    mavlink_msg_set_position_target_local_ned_pack(
        GCS_SYS_ID,
        GCS_COMP_ID,
        &msg,
        static_cast<uint32_t>(esp_timer_get_time() / 1000ULL),
        targetSys,
        targetComp,
        MAV_FRAME_BODY_OFFSET_NED,
        typeMask,
        0.0f, 0.0f, 0.0f,
        vx, vy, vz,
        0.0f, 0.0f, 0.0f,
        0.0f,
        yawRate
    );
    sendMavlinkMessage(msg);
}

uint32_t g_desiredMode = 4; // Default flight mode: GUIDED (4) unless LOITER (5) enabled
uint32_t g_lastAppMode = 4;
int64_t  g_modeGraceUntilUs = 0;
bool     g_appOverrideActive = false;
bool     g_safetyRcTakeover = false;
bool     g_calibrationMode = false;
bool     g_pendingTakeoff = false;
int64_t  g_pendingTakeoffUs = 0;
bool     g_takeoffHoldActive = false;
int64_t  g_takeoffHoldStartUs = 0;

void sendRcChannelsOverride(uint8_t targetSys, uint8_t targetComp,
                            uint16_t ch1, uint16_t ch2,
                            uint16_t ch3, uint16_t ch4, uint16_t auxCh6) {
    mavlink_message_t rcMsg;
    mavlink_msg_rc_channels_override_pack(
        GCS_SYS_ID, GCS_COMP_ID, &rcMsg,
        targetSys, targetComp,
        ch1, ch2, ch3, ch4,
        UINT16_MAX, auxCh6, UINT16_MAX, UINT16_MAX,
        UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX,
        UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX,
        UINT16_MAX, UINT16_MAX
    );
    sendMavlinkMessage(rcMsg);
}

void executeUplinkCommand(uint8_t cmdId, uint8_t targetSys, uint8_t targetComp,
                          bool isArmed, uint32_t currentMode, int64_t nowUs) {
    switch (cmdId) {
        case CMD_ARM:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            // Enforce GUIDED (4) on arm unless LOITER (5) is enabled
            if (g_desiredMode == 5) {
                g_lastAppMode = 5;
                if (currentMode != 5) sendArduCopterMode(targetSys, 5);
            } else {
                g_desiredMode = 4;
                g_lastAppMode = 4;
                if (currentMode != 4) sendArduCopterMode(targetSys, 4);
            }
            g_modeGraceUntilUs = nowUs + 1500000;
            sendCommandLong(targetSys, targetComp, MAV_CMD_COMPONENT_ARM_DISARM,
                            1.0f, 0, 0, 0, 0, 0, 0);
            break;
        case CMD_DISARM:
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendCommandLong(targetSys, targetComp, MAV_CMD_COMPONENT_ARM_DISARM,
                            0.0f, 0, 0, 0, 0, 0, 0);
            break;
        case CMD_FORCE_DISARM:
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendCommandLong(targetSys, targetComp, MAV_CMD_COMPONENT_ARM_DISARM,
                            0.0f, 21196.0f, 0, 0, 0, 0, 0);
            pushLogMessage(4, "FORCE DISARM SENT", 17);
            break;
        case CMD_TAKEOFF:
            // ArduCopter MAV_CMD_NAV_TAKEOFF requires GUIDED mode and armed motors
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_desiredMode = 4;
            g_lastAppMode = 4;
            g_modeGraceUntilUs = nowUs + 1500000;
            if (currentMode != 4) {
                sendArduCopterMode(targetSys, 4);
            }
            if (isArmed && currentMode == 4) {
                g_pendingTakeoff = false;
                g_takeoffHoldActive = true;
                g_takeoffHoldStartUs = nowUs;
                sendCommandLong(targetSys, targetComp, MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 2.0f);
                pushLogMessage(6, "GUIDED TAKEOFF (2.0m)", 21);
            } else {
                if (!isArmed) {
                    sendCommandLong(targetSys, targetComp, MAV_CMD_COMPONENT_ARM_DISARM,
                                    1.0f, 0, 0, 0, 0, 0, 0);
                }
                g_pendingTakeoff = true;
                g_pendingTakeoffUs = nowUs;
                pushLogMessage(6, "ARMING FOR GUIDED TAKEOFF...", 28);
            }
            break;
        case CMD_LAND:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_desiredMode = 9;
            g_lastAppMode = 9;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 9);
            sendCommandLong(targetSys, targetComp, MAV_CMD_NAV_LAND,
                            0, 0, 0, 0, 0, 0, 0);
            pushLogMessage(6, "LANDING (LAND MODE)", 19);
            break;
        case CMD_ALT_HOLD:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_lastAppMode = 2;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 2);
            break;
        case CMD_POS_HOLD:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_lastAppMode = 16;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 16);
            break;
        case CMD_LOITER:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_desiredMode = 5;
            g_lastAppMode = 5;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 5);
            break;
        case CMD_RTL:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_desiredMode = 6;
            g_lastAppMode = 6;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 6);
            break;
        case CMD_GUIDED:
            g_safetyRcTakeover = false;
            g_appOverrideActive = true;
            g_desiredMode = 4;
            g_lastAppMode = 4;
            g_modeGraceUntilUs = nowUs + 1500000;
            g_pendingTakeoff = false;
            g_takeoffHoldActive = false;
            sendArduCopterMode(targetSys, 4);
            break;
        case CMD_CAL_ON:
            g_safetyRcTakeover = false;
            g_calibrationMode = true;
            pushLogMessage(6, "QGC CALIBRATION OVERRIDE ON", 27);
            break;
        case CMD_CAL_OFF:
            g_calibrationMode = false;
            pushLogMessage(6, "QGC CALIBRATION OVERRIDE OFF", 28);
            break;
        case CMD_SERVO_OPEN:
            portENTER_CRITICAL(&g_stateMux);
            g_rc.auxPwm = 2000;
            portEXIT_CRITICAL(&g_stateMux);
            sendCommandLong(targetSys, targetComp, MAV_CMD_DO_SET_SERVO,
                            9.0f, 2000.0f, 0, 0, 0, 0, 0);
            break;
        case CMD_SERVO_CLOSE:
            portENTER_CRITICAL(&g_stateMux);
            g_rc.auxPwm = 1000;
            portEXIT_CRITICAL(&g_stateMux);
            sendCommandLong(targetSys, targetComp, MAV_CMD_DO_SET_SERVO,
                            9.0f, 1000.0f, 0, 0, 0, 0, 0);
            break;
        default:
            break;
    }
}

void handleBinaryWsFrame(AsyncWebSocketClient* client, const uint8_t* data, size_t len) {
    if (len == WS_RC_FRAME_LEN) {
        const uint16_t roll     = clampPwm(readU16LE(data + 0));
        const uint16_t pitch    = clampPwm(readU16LE(data + 2));
        const uint16_t throttle = clampPwm(readU16LE(data + 4));
        const uint16_t yaw      = clampPwm(readU16LE(data + 6));
        const uint16_t auxPwm   = clampPwm(readU16LE(data + 8));
        const uint8_t  cmdId    = data[10];
        const int64_t  nowUs    = esp_timer_get_time();

        bool restoredFromRtl = false;
        portENTER_CRITICAL(&g_stateMux);
        restoredFromRtl = g_rc.rtlTriggered;
        g_rc.roll           = roll;
        g_rc.pitch          = pitch;
        g_rc.throttle       = throttle;
        g_rc.yaw            = yaw;
        g_rc.auxPwm         = auxPwm;
        g_rc.lastRxUs       = nowUs;
        g_rc.hasPacket      = true;
        g_rc.failsafe       = false;
        g_rc.wsDisconnected = false;
        g_rc.rtlTriggered   = false;
        g_rc.rtlRetries     = 0;
        if (cmdId != CMD_NONE) {
            pushCommandLocked(cmdId);
        }
        portEXIT_CRITICAL(&g_stateMux);
        if (restoredFromRtl) {
            pushLogMessage(6, "WIFI LINK RESTORED", 18);
        }
        return;
    }

    // Echo 5-byte RTT ping frames back with zero heap allocation
    if (len == WS_PING_FRAME_LEN && data[0] == WS_PING_MAGIC) {
        if (client != nullptr && client->canSend()) {
            client->binary(data, WS_PING_FRAME_LEN);
        }
    }
}

void onWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
    switch (type) {
        case WS_EVT_CONNECT:
            if (client != nullptr && client->client() != nullptr) {
                // Disable TCP Nagle buffering for sub-10ms control responsiveness
                client->client()->setNoDelay(true);
            }
            // Enforce single active TX client so stale sockets never block reconnection
            srv->cleanupClients(1);
            break;

        case WS_EVT_DISCONNECT:
            // Stage 1 immediate neutral hold; Stage 2 Auto-RTL fires 2.5s after last packet if armed
            portENTER_CRITICAL(&g_stateMux);
            g_rc.wsDisconnected = true;
            g_rc.failsafe = true;
            portEXIT_CRITICAL(&g_stateMux);
            break;

        case WS_EVT_DATA: {
            AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
            if (info != nullptr && info->final && info->index == 0 &&
                info->len == len && info->opcode == WS_BINARY) {
                handleBinaryWsFrame(client, data, len);
            }
            break;
        }

        case WS_EVT_PONG:
        case WS_EVT_ERROR:
        default:
            break;
    }
}

void processMavlinkMessage(const mavlink_message_t& msg, int64_t nowUs) {
    if (msg.sysid == GCS_SYS_ID) return;

    switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
            mavlink_heartbeat_t hb;
            mavlink_msg_heartbeat_decode(&msg, &hb);
            if (hb.type == MAV_TYPE_GCS) break;

            bool firstDiscover = false;
            bool rcFailsafeNow = false;
            portENTER_CRITICAL(&g_stateMux);
            firstDiscover = (g_telem.lastFcHbUs == 0);
            rcFailsafeNow = g_rc.failsafe;
            g_telem.fcSysId    = msg.sysid;
            g_telem.fcCompId   = msg.compid;
            g_telem.baseMode   = hb.base_mode;
            g_telem.customMode = hb.custom_mode;
            g_telem.armed      = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            g_telem.lastFcHbUs = nowUs;
            portEXIT_CRITICAL(&g_stateMux);

            if (firstDiscover) {
                requestTelemetryStreams(msg.sysid, msg.compid);
            } else if (g_appOverrideActive && !g_safetyRcTakeover && !g_calibrationMode &&
                       !rcFailsafeNow && (nowUs > g_modeGraceUntilUs)) {
                const bool allowedRtlToLand = (g_lastAppMode == 6 && hb.custom_mode == 9);
                if (hb.custom_mode != g_lastAppMode && !allowedRtlToLand) {
                    // External mode switch flip (e.g. hardware Safety RC switch) -> release App override
                    g_safetyRcTakeover = true;
                    g_pendingTakeoff = false;
                    g_takeoffHoldActive = false;
                    pushLogMessage(4, "SAFETY RC TAKEOVER -> APP RELEASED", 34);
                }
            }
            break;
        }

        case MAVLINK_MSG_ID_GPS_RAW_INT: {
            mavlink_gps_raw_int_t gps;
            mavlink_msg_gps_raw_int_decode(&msg, &gps);
            portENTER_CRITICAL(&g_stateMux);
            g_telem.sats    = gps.satellites_visible;
            g_telem.fixType = gps.fix_type;
            portEXIT_CRITICAL(&g_stateMux);
            break;
        }

        case MAVLINK_MSG_ID_ATTITUDE: {
            mavlink_attitude_t att;
            mavlink_msg_attitude_decode(&msg, &att);
            portENTER_CRITICAL(&g_stateMux);
            g_telem.rollRad  = att.roll;
            g_telem.pitchRad = att.pitch;
            g_telem.yawRad   = att.yaw;
            portEXIT_CRITICAL(&g_stateMux);
            break;
        }

        case MAVLINK_MSG_ID_SYS_STATUS: {
            mavlink_sys_status_t sys;
            mavlink_msg_sys_status_decode(&msg, &sys);
            portENTER_CRITICAL(&g_stateMux);
            g_telem.voltageMv = sys.voltage_battery;
            portEXIT_CRITICAL(&g_stateMux);
            break;
        }

        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
            mavlink_global_position_int_t gpos;
            mavlink_msg_global_position_int_decode(&msg, &gpos);
            portENTER_CRITICAL(&g_stateMux);
            g_telem.relAltMm = gpos.relative_alt;
            portEXIT_CRITICAL(&g_stateMux);
            break;
        }

        case MAVLINK_MSG_ID_STATUSTEXT: {
            mavlink_statustext_t st;
            mavlink_msg_statustext_decode(&msg, &st);
            pushLogMessage(st.severity, st.text, sizeof(st.text));
            break;
        }

        case MAVLINK_MSG_ID_COMMAND_ACK: {
            mavlink_command_ack_t ack;
            mavlink_msg_command_ack_decode(&msg, &ack);
            char ackBuf[LOG_TEXT_MAX];
            const char* resStr = "UNKNOWN";
            uint8_t sev = 6; // MAV_SEVERITY_INFO
            switch (ack.result) {
                case MAV_RESULT_ACCEPTED:             resStr = "ACCEPTED"; sev = 6; break;
                case MAV_RESULT_TEMPORARILY_REJECTED: resStr = "TEMP REJECT"; sev = 4; break;
                case MAV_RESULT_DENIED:               resStr = "DENIED"; sev = 3; break;
                case MAV_RESULT_UNSUPPORTED:          resStr = "UNSUPPORTED"; sev = 3; break;
                case MAV_RESULT_FAILED:               resStr = "FAILED"; sev = 3; break;
                case MAV_RESULT_IN_PROGRESS:          resStr = "IN PROGRESS"; sev = 6; break;
                default: break;
            }
            snprintf(ackBuf, sizeof(ackBuf), "CMD %u: %s",
                     static_cast<unsigned>(ack.command), resStr);
            pushLogMessage(sev, ackBuf, sizeof(ackBuf));
            break;
        }

        default:
            break;
    }
}

bool g_wdtSubscribed = false;
volatile bool g_baudLocked = false;
uint32_t g_activeBaud = UART_BAUD_PRIMARY;

void initHardwareWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdtCfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    if (esp_task_wdt_reconfigure(&wdtCfg) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_init(&wdtCfg);
    }
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
    g_wdtSubscribed = (esp_task_wdt_add(nullptr) == ESP_OK);
}

// Core 1: Deterministic MAVLink UART RX/TX, 50 Hz RC Override, 250ms Failsafe & WDT
void mavlinkTask(void* /*pvParams*/) {
    initHardwareWatchdog();

    int64_t lastRcSendUs    = 0;
    int64_t lastVelSendUs   = 0;
    int64_t lastHbSendUs    = 0;
    int64_t lastStreamReqUs = 0;
    int64_t lastBaudProbeUs = esp_timer_get_time();

    for (;;) {
        const int64_t nowUs = esp_timer_get_time();

        // 1. Non-blocking UART1 ring-buffer drain
        int rxBudget = 256;
        while (Serial1.available() > 0 && rxBudget-- > 0) {
            const uint8_t byteIn = static_cast<uint8_t>(Serial1.read());
            if (mavlink_parse_char(MAVLINK_COMM_0, byteIn, &g_mavRxMsg, &g_mavRxStatus)) {
                if (!g_baudLocked) {
                    g_baudLocked = true;
                    char linkBuf[LOG_TEXT_MAX];
                    snprintf(linkBuf, sizeof(linkBuf), "FC LINK LOCKED @ %lu BAUD",
                             static_cast<unsigned long>(g_activeBaud));
                    pushLogMessage(6, linkBuf, sizeof(linkBuf));
                }
                processMavlinkMessage(g_mavRxMsg, nowUs);
            }
        }

        // Non-blocking auto-baud between 115200 and 57600 until first valid MAVLink frame
        if (!g_baudLocked && (nowUs - lastBaudProbeUs) >= AUTOBAUD_PROBE_US) {
            lastBaudProbeUs = nowUs;
            g_activeBaud = (g_activeBaud == UART_BAUD_PRIMARY) ? UART_BAUD_SECONDARY : UART_BAUD_PRIMARY;
            Serial1.updateBaudRate(g_activeBaud);
            memset(&g_mavRxStatus, 0, sizeof(g_mavRxStatus));
        }

        // Snapshot target FC IDs, armed state, altitude, and current mode
        uint8_t  targetSys   = 1;
        uint8_t  targetComp  = MAV_COMP_ID_AUTOPILOT1;
        bool     isArmed     = false;
        uint32_t currentMode = 0;
        int32_t  relAltMm    = 0;
        portENTER_CRITICAL(&g_stateMux);
        targetSys   = g_telem.fcSysId;
        targetComp  = g_telem.fcCompId;
        isArmed     = g_telem.armed;
        currentMode = g_telem.customMode;
        relAltMm    = g_telem.relAltMm;
        portEXIT_CRITICAL(&g_stateMux);

        if (!isArmed) {
            g_takeoffHoldActive = false;
        }

        // 2. Drain discrete tactical commands immediately
        uint8_t cmdId = CMD_NONE;
        while (popCommand(cmdId)) {
            executeUplinkCommand(cmdId, targetSys, targetComp, isArmed, currentMode, nowUs);
        }

        // Handle deferred NAV_TAKEOFF once FC confirms ARMED + GUIDED
        if (g_pendingTakeoff) {
            if (isArmed && currentMode == 4) {
                g_pendingTakeoff = false;
                g_takeoffHoldActive = true;
                g_takeoffHoldStartUs = nowUs;
                sendCommandLong(targetSys, targetComp, MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 2.0f);
                pushLogMessage(6, "GUIDED TAKEOFF (2.0m)", 21);
            } else if ((nowUs - g_pendingTakeoffUs) >= TAKEOFF_PENDING_TIMEOUT_US) {
                g_pendingTakeoff = false;
                pushLogMessage(3, "TAKEOFF ABORTED: NOT ARMED", 26);
            }
        }

        // 3. 50 Hz RC_CHANNELS_OVERRIDE + 2-Stage Failsafe (250ms Hold -> 2.5s Auto-RTL)
        if ((nowUs - lastRcSendUs) >= RC_OVERRIDE_INTERVAL_US) {
            lastRcSendUs = nowUs;

            uint16_t roll = 1500, pitch = 1500, throttle = 1000, yaw = 1500, aux = 1000;
            bool triggerRtlNow = false;
            bool linkActive = false;
            bool inTimedOut = true;
            portENTER_CRITICAL(&g_stateMux);
            const int64_t silenceUs = g_rc.hasPacket ? (nowUs - g_rc.lastRxUs) : 0;
            const bool timedOut = !g_rc.hasPacket ||
                                  g_rc.wsDisconnected ||
                                  (silenceUs > RC_FAILSAFE_TIMEOUT_US);
            inTimedOut = timedOut;
            if (timedOut) {
                g_rc.failsafe = true;
                g_rc.roll     = 1500;
                g_rc.pitch    = 1500;
                g_rc.yaw      = 1500;
                // Hold mid-stick (1500) if armed in flight; keep min (1000) while disarmed
                g_rc.throttle = isArmed ? 1500 : 1000;

                // Stage 2: Sustained Wi-Fi loss (>= 2.5 s) while armed -> Auto-RTL
                if (g_rc.hasPacket && isArmed && silenceUs >= WIFI_RTL_TIMEOUT_US) {
                    const bool alreadyRtlOrLand = (currentMode == 6 || currentMode == 9);
                    if (!alreadyRtlOrLand && g_rc.rtlRetries < 3 &&
                        (!g_rc.rtlTriggered || (nowUs - g_rc.lastRtlSendUs) >= RTL_RETRY_INTERVAL_US)) {
                        g_rc.rtlTriggered  = true;
                        g_rc.lastRtlSendUs = nowUs;
                        g_rc.rtlRetries++;
                        triggerRtlNow = true;
                    }
                }
            }
            linkActive = g_rc.hasPacket && !timedOut;
            roll     = g_rc.roll;
            pitch    = g_rc.pitch;
            throttle = g_rc.throttle;
            yaw      = g_rc.yaw;
            aux      = g_rc.auxPwm;
            portEXIT_CRITICAL(&g_stateMux);

            if (triggerRtlNow) {
                g_lastAppMode = 6;
                g_modeGraceUntilUs = nowUs + 1500000;
                sendArduCopterMode(targetSys, 6); // 6 = RTL
                pushLogMessage(2, "FAILSAFE: WIFI LOST -> AUTO RTL", 31);
            }

            // 4-State Control Arbitration:
            // Only override CH1-CH4 when Phone is active, NOT in Safety RC Takeover,
            // and either in LOITER (5) or QGC/MP Calibration Mode.
            // Sending 0 releases CH1-CH4 immediately back to physical Safety RC receiver!
            const bool useRcStickOverride =
                !g_safetyRcTakeover &&
                (g_calibrationMode || (linkActive && currentMode == 5) ||
                 (inTimedOut && isArmed && currentMode == 5 && !g_rc.rtlTriggered));

            if (useRcStickOverride) {
                sendRcChannelsOverride(targetSys, targetComp, roll, pitch, throttle, yaw, aux);
            } else {
                // Release CH1-CH4 (0) so physical Safety RC sticks + ARM/DISARM always work
                sendRcChannelsOverride(targetSys, targetComp, 0, 0, 0, 0, aux);
            }

            // Release takeoff hold once climb target is near, timed out, or pilot moves sticks
            if (g_takeoffHoldActive) {
                const bool altReached = (relAltMm >= TAKEOFF_DONE_ALT_MM);
                const bool holdExpired = (nowUs - g_takeoffHoldStartUs) >= TAKEOFF_HOLD_TIMEOUT_US;
                const bool pilotTakeover = (abs(static_cast<int32_t>(roll) - 1500) > 80) ||
                                           (abs(static_cast<int32_t>(pitch) - 1500) > 80) ||
                                           (abs(static_cast<int32_t>(yaw) - 1500) > 80) ||
                                           (throttle > 1650);
                if (altReached || holdExpired || pilotTakeover) {
                    g_takeoffHoldActive = false;
                }
            }

            // 3b. 20 Hz GUIDED velocity target (only when armed in GUIDED, no climb guard, no Safety RC takeover)
            if (isArmed && currentMode == 4 && !g_pendingTakeoff && !g_takeoffHoldActive &&
                !g_safetyRcTakeover && (nowUs - lastVelSendUs) >= GUIDED_VEL_INTERVAL_US) {
                lastVelSendUs = nowUs;
                sendGuidedVelocity(targetSys, targetComp, roll, pitch, throttle, yaw);
            }
        }

        // 4. 1 Hz GCS Heartbeat
        if ((nowUs - lastHbSendUs) >= HEARTBEAT_INTERVAL_US) {
            lastHbSendUs = nowUs;
            sendGcsHeartbeat();
        }

        // 5. Periodic 10 Hz Data Stream Request refresh (survives FC brownouts/reboots)
        if (lastStreamReqUs == 0 || (nowUs - lastStreamReqUs) >= STREAM_REQ_INTERVAL_US) {
            lastStreamReqUs = nowUs;
            requestTelemetryStreams(targetSys, targetComp);
        }

        if (g_wdtSubscribed) {
            esp_task_wdt_reset();
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// Core 0: 10 Hz Binary WebSocket Telemetry Broadcaster & Client Housekeeping
void wsTelemetryTask(void* /*pvParams*/) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(WS_TELEM_PERIOD_MS);

    for (;;) {
        if (ws.count() > 0 && ws.availableForWriteAll()) {
            const int64_t nowUs = esp_timer_get_time();

            SharedTelemetry snap;
            bool rcFailsafe = false;
            portENTER_CRITICAL(&g_stateMux);
            snap = g_telem;
            rcFailsafe = g_rc.failsafe;
            portEXIT_CRITICAL(&g_stateMux);

            const bool fcAlive = (snap.lastFcHbUs != 0) &&
                                 ((nowUs - snap.lastFcHbUs) <= FC_LINK_TIMEOUT_US);
            const uint8_t flags = static_cast<uint8_t>(
                (snap.armed ? 0x01 : 0x00) |
                (fcAlive    ? 0x02 : 0x00) |
                (rcFailsafe ? 0x04 : 0x00)
            );

            writeI16LE(g_wsTelemBuf + 0, radToMilliradClamped(snap.rollRad));
            writeI16LE(g_wsTelemBuf + 2, radToMilliradClamped(snap.pitchRad));
            writeI16LE(g_wsTelemBuf + 4, radToMilliradClamped(snap.yawRad));
            writeU16LE(g_wsTelemBuf + 6, snap.voltageMv);
            g_wsTelemBuf[8]  = snap.sats;
            g_wsTelemBuf[9]  = snap.fixType;
            g_wsTelemBuf[10] = flags;
            writeU16LE(g_wsTelemBuf + 11, static_cast<uint16_t>(snap.customMode & 0xFFFF));
            g_wsTelemBuf[13] = snap.baseMode;

            ws.binaryAll(g_wsTelemBuf, WS_TELEM_FRAME_LEN);

            // Drain MAVLink STATUSTEXT / COMMAND_ACK log frames over WebSocket
            LogEntry entry;
            while (ws.availableForWriteAll() && popLogMessage(entry)) {
                size_t textLen = entry.len;
                g_wsLogBuf[0] = WS_LOG_MAGIC_0;
                g_wsLogBuf[1] = WS_LOG_MAGIC_1;
                g_wsLogBuf[2] = entry.severity;
                memcpy(g_wsLogBuf + 3, entry.text, textLen);
                while (textLen < LOG_MIN_TEXT_PAD) {
                    g_wsLogBuf[3 + textLen++] = ' ';
                }
                ws.binaryAll(g_wsLogBuf, 3 + textLen);
            }
        }

        vTaskDelayUntil(&lastWake, periodTicks);
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("[DTX] Booting ESP32-S3 Transceiver...");

    // UART1 connected to Radiolink MiniPix TELEM2 (XIAO ESP32-S3 D7=GPIO44 RX, D6=GPIO43 TX)
    Serial1.setRxBufferSize(UART_RX_BUF_SIZE);
    Serial1.begin(UART_BAUD_PRIMARY, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

    // Mount LittleFS for PWA UI assets (/index.html, /app.js)
    if (!LittleFS.begin(false)) {
        Serial.println("[DTX] LittleFS mount failed!");
    } else {
        Serial.println("[DTX] LittleFS mounted");
    }

    // Configure Dedicated 2.4 GHz SoftAP (HT20 + b/g/n fallback + brownout-safe 18.5dBm)
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    const bool apOk = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, AP_MAX_CLIENTS);
    WiFi.softAPConfig(
        IPAddress(192, 168, 4, 1),
        IPAddress(192, 168, 4, 1),
        IPAddress(255, 255, 255, 0)
    );
    esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#ifdef WIFI_BW_HT20
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
#else
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
#endif
    esp_wifi_set_inactive_time(WIFI_IF_AP, 30);
    WiFi.setTxPower(WIFI_POWER_18_5dBm);
    esp_wifi_set_ps(WIFI_PS_NONE);
    Serial.printf("[DTX] SoftAP %s SSID=%s IP=%s (HT20 18.5dBm)\n",
                  apOk ? "OK" : "FAIL", AP_SSID, WiFi.softAPIP().toString().c_str());

    const esp_reset_reason_t rr = esp_reset_reason();
    if (rr == ESP_RST_BROWNOUT) {
        pushLogMessage(2, "ESP RESET: BROWNOUT (CHECK 5V BEC)", 34);
    } else if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
        pushLogMessage(3, "ESP RESET: WATCHDOG", 19);
    }

    // WebSocket + Static HTTP Server
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);
    server.serveStatic("/", LittleFS, "/")
          .setDefaultFile("index.html")
          .setCacheControl("no-cache");
    server.onNotFound([](AsyncWebServerRequest* req) {
        req->redirect("/");
    });
    server.begin();

    // Pin Wi-Fi/WebSocket telemetry broadcast to Core 0
    xTaskCreatePinnedToCore(
        wsTelemetryTask,
        "ws_telem_core0",
        4096,
        nullptr,
        2,
        nullptr,
        0
    );

    // Pin deterministic MAVLink UART & RC failsafe loop to Core 1
    xTaskCreatePinnedToCore(
        mavlinkTask,
        "mavlink_core1",
        6144,
        nullptr,
        3,
        nullptr,
        1
    );
}

void loop() {
    // All real-time work runs in pinned Core 0 & Core 1 FreeRTOS tasks
    vTaskDelay(pdMS_TO_TICKS(1000));
}
