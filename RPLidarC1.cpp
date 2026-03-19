#include "RPLidarC1.h"

// ── Constructor ───────────────────────────────────────────────────────────────
RPLidarC1::RPLidarC1(HardwareSerial* serial)
    : _serial(serial), _scanning(false), _timeout_ms(2000) {}

// ── begin ─────────────────────────────────────────────────────────────────────
bool RPLidarC1::begin(uint32_t baudrate, uint32_t timeout_ms, int rxpin, int txpin) {
    _timeout_ms = timeout_ms;
    if (!_serial) return false;

    _serial->begin(baudrate, SERIAL_8N1, rxpin, txpin);
    delay(200);
    _flush();

    reset();
    delay(500);

    RPLidarHealth health;
    if (!get_health(&health)) {
        Serial.println("[LIDAR] begin(): get_health failed");  // keep — startup error
        return false;
    }
    print_health(&health);
    return true;
}

void RPLidarC1::end() {
    stop_scan();
    if (_serial) _serial->end();
}

// ── reset ─────────────────────────────────────────────────────────────────────
bool RPLidarC1::reset() {
    // Serial.println("[LIDAR] Sending RESET...");     // removed — not useful normally
    _scanning = false;
    if (!_send_command(RPLIDAR_CMD_RESET)) return false;
    delay(1000);
    _flush();
    // Serial.println("[LIDAR] Reset complete.");      // removed — not useful normally
    return true;
}

// ── get_health ────────────────────────────────────────────────────────────────
bool RPLidarC1::get_health(RPLidarHealth* health) {
    if (!health) return false;

    _flush();
    if (!_send_command(RPLIDAR_CMD_GET_HEALTH)) return false;

    uint8_t  ans_type = 0;
    uint32_t data_len = 0;
    if (!_read_response_descriptor(&ans_type, &data_len)) {
        Serial.println("[LIDAR] get_health: descriptor read failed");  // keep — error
        return false;
    }

    if (ans_type != 0x06 && ans_type != 0x03) {
        Serial.print("[LIDAR] get_health: unexpected ans_type=0x");    // keep — error
        Serial.println(ans_type, HEX);
        return false;
    }

    uint8_t buf[3] = {0};
    if (!_read_bytes(buf, 3)) {
        Serial.println("[LIDAR] get_health: payload read timeout");    // keep — error
        return false;
    }

    health->status     = buf[0];
    health->error_code = ((uint16_t)buf[2] << 8) | buf[1];
    return true;
}

// ── start_scan ────────────────────────────────────────────────────────────────
bool RPLidarC1::start_scan(bool force) {
    _flush();
    uint8_t cmd = force ? RPLIDAR_CMD_FORCE_SCAN : RPLIDAR_CMD_SCAN;
    if (!_send_command(cmd)) return false;

    uint8_t  ans_type = 0;
    uint32_t data_len = 0;
    if (!_read_response_descriptor(&ans_type, &data_len)) {
        Serial.println("[LIDAR] start_scan: descriptor read failed");  // keep — error
        return false;
    }

    if (ans_type != RPLIDAR_ANS_TYPE_MEASUREMENT) {
        Serial.print("[LIDAR] start_scan: unexpected ans_type=0x");    // keep — error
        Serial.println(ans_type, HEX);
        return false;
    }

    _scanning = true;
    // Serial.println("[LIDAR] Scanning started.");    // removed — not useful normally
    return true;
}

// ── stop_scan ─────────────────────────────────────────────────────────────────
bool RPLidarC1::stop_scan() {
    _send_command(RPLIDAR_CMD_STOP);
    _scanning = false;
    delay(10);
    _flush();
    return true;
}

bool RPLidarC1::is_scanning() { return _scanning; }

void RPLidarC1::set_timeout(uint32_t timeout_ms) { _timeout_ms = timeout_ms; }

// ── get_measurement ───────────────────────────────────────────────────────────
bool RPLidarC1::get_measurement(RPLidarMeasurement* measurement) {
    if (!measurement || !_scanning) return false;

    uint8_t  buf[5];
    uint32_t deadline = millis() + _timeout_ms;

    while (millis() < deadline) {
        if (!_serial->available()) { delay(1); continue; }

        uint8_t b0 = _serial->read();

        bool start_bit = (b0 & 0x01) != 0;
        bool check_bit = (b0 & 0x02) != 0;
        if (start_bit == check_bit) {
            continue;
        }

        buf[0] = b0;
        if (!_read_bytes(buf + 1, 4, deadline - millis())) return false;

        if ((buf[2] & 0x01) == 0) continue;

        if (_parse_scan_packet(buf, measurement)) {
            measurement->timestamp = millis();
            return true;
        }
    }
    return false;
}

// ── _parse_scan_packet ────────────────────────────────────────────────────────
bool RPLidarC1::_parse_scan_packet(const uint8_t* buf, RPLidarMeasurement* m) {
    m->quality    = buf[0] >> 2;
    m->start_flag = (buf[0] & 0x01) != 0;

    uint16_t angle_q6 = ((uint16_t)buf[2] << 8 | buf[1]) >> 1;
    m->angle = angle_q6 / 64.0f;
    if (m->angle >= 360.0f) m->angle -= 360.0f;

    uint16_t dist_q2 = ((uint16_t)buf[4] << 8) | buf[3];
    m->distance = dist_q2 / 4.0f;

    return true;
}

// ── _send_command ─────────────────────────────────────────────────────────────
bool RPLidarC1::_send_command(uint8_t cmd) {
    if (!_serial) return false;
    uint8_t pkt[2] = { RPLIDAR_SYNC_BYTE1, cmd };
    _serial->write(pkt, 2);
    _serial->flush();
    // Serial.print("[LIDAR] TX: 0xA5 0x");    // removed — too frequent, not useful
    // Serial.println(cmd, HEX);               // removed — too frequent, not useful
    return true;
}

// ── _read_response_descriptor ─────────────────────────────────────────────────
bool RPLidarC1::_read_response_descriptor(uint8_t* ans_type, uint32_t* data_len) {
    uint8_t desc[7] = {0};
    if (!_read_bytes(desc, 7)) {
        Serial.println("[LIDAR] descriptor: read timeout");    // keep — error
        return false;
    }

    if (desc[0] != RPLIDAR_SYNC_BYTE1 || desc[1] != RPLIDAR_SYNC_BYTE2) {
        Serial.print("[LIDAR] descriptor: bad sync  0x");      // keep — error
        Serial.print(desc[0], HEX); Serial.print(" 0x");
        Serial.println(desc[1], HEX);
        Serial.print("[LIDAR] raw descriptor: ");
        for (int i = 0; i < 7; i++) {
            if (desc[i] < 0x10) Serial.print("0");
            Serial.print(desc[i], HEX); Serial.print(" ");
        }
        Serial.println();
        return false;
    }

    *data_len = ((uint32_t)desc[5] << 24 | (uint32_t)desc[4] << 16 |
                 (uint32_t)desc[3] <<  8 | (uint32_t)desc[2]) & 0x3FFFFFFF;
    *ans_type = desc[6];

    // Serial.print("[LIDAR] descriptor OK  type=0x");   // removed — not useful normally
    // Serial.print(*ans_type, HEX);                     // removed — not useful normally
    // Serial.print("  len=");                           // removed — not useful normally
    // Serial.println(*data_len);                        // removed — not useful normally
    return true;
}

// ── _read_bytes ───────────────────────────────────────────────────────────────
bool RPLidarC1::_read_bytes(uint8_t* buf, uint32_t len, uint32_t timeout_ms) {
    if (timeout_ms == 0) timeout_ms = _timeout_ms;
    uint32_t deadline = millis() + timeout_ms;
    uint32_t received = 0;
    while (received < len && millis() < deadline) {
        if (_serial->available()) {
            buf[received++] = _serial->read();
        } else {
            delay(1);
        }
    }
    return (received == len);
}

// ── _flush ────────────────────────────────────────────────────────────────────
void RPLidarC1::_flush() {
    if (_serial) {
        delay(20);
        while (_serial->available()) _serial->read();
    }
}

// ── Utility ───────────────────────────────────────────────────────────────────
void RPLidarC1::print_health(RPLidarHealth* health) {
    Serial.println("[LIDAR] === Health ===");
    Serial.print("[LIDAR] Status: ");
    Serial.println(get_health_status_string(health->status));
    Serial.print("[LIDAR] Error code: 0x");
    Serial.println(health->error_code, HEX);
}

const char* RPLidarC1::get_health_status_string(uint8_t status) {
    switch (status) {
        case RPLIDAR_STATUS_OK:      return "OK";
        case RPLIDAR_STATUS_WARNING: return "WARNING";
        case RPLIDAR_STATUS_ERROR:   return "ERROR";
        default:                     return "UNKNOWN";
    }
}