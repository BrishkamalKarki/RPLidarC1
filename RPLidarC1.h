//    RPLidarC1 library
//    Communication speed should be 460800

//    Wiring:
//    RPLidar VCC (RED)    -> 5V
//    RPLidar GND (BLACK)  -> GND
//    RPLidar TX  (YELLOW) -> ESP32 RX pin (e.g. GPIO 33)
//    RPLidar RX  (GREEN)  -> ESP32 TX pin (e.g. GPIO 26)

#ifndef RPLIDARC1_H
#define RPLIDARC1_H

#include <Arduino.h>
#include <HardwareSerial.h>

// ── Protocol sync bytes ──────────────────────────────────────────────────────
#define RPLIDAR_SYNC_BYTE1          0xA5
#define RPLIDAR_SYNC_BYTE2          0x5A

// ── Host → Device commands ───────────────────────────────────────────────────
#define RPLIDAR_CMD_STOP            0x25
#define RPLIDAR_CMD_RESET           0x40
#define RPLIDAR_CMD_SCAN            0x20
#define RPLIDAR_CMD_FORCE_SCAN      0x21
#define RPLIDAR_CMD_GET_INFO        0x50
#define RPLIDAR_CMD_GET_HEALTH      0x52

// ── Response descriptor: byte[6] answer type ─────────────────────────────────
#define RPLIDAR_ANS_TYPE_DEVINFO    0x04
#define RPLIDAR_ANS_TYPE_DEVHEALTH  0x06   // 0x06 per standard protocol spec
#define RPLIDAR_ANS_TYPE_MEASUREMENT 0x81

// ── Health status codes ───────────────────────────────────────────────────────
#define RPLIDAR_STATUS_OK           0x00
#define RPLIDAR_STATUS_WARNING      0x01
#define RPLIDAR_STATUS_ERROR        0x02

// ── Minimum quality to accept (0 = accept everything) ────────────────────────
#define RPLIDAR_MIN_QUALITY         0      // Set >0 to filter noisy readings

// ── Data structures ───────────────────────────────────────────────────────────
struct RPLidarMeasurement {
    float    angle;       // degrees, 0–360
    float    distance;    // mm
    uint8_t  quality;     // 0–63  (C1 uses 6-bit quality)
    bool     start_flag;  // true = first point of a new 360° scan
    uint32_t timestamp;   // millis() at reception
};

struct RPLidarHealth {
    uint8_t  status;
    uint16_t error_code;
};

// ── Class ─────────────────────────────────────────────────────────────────────
class RPLidarC1 {
public:
    RPLidarC1(HardwareSerial* serial);

    // Call once in setup().  Returns false if health check fails.
    bool begin(uint32_t baudrate  = 460800,
               uint32_t timeout_ms = 2000,
               int rxpin = 33,
               int txpin = 26);
    void end();

    bool get_health(RPLidarHealth* health);

    bool start_scan(bool force = false);
    bool stop_scan();
    bool is_scanning();

    // Blocks up to _timeout_ms waiting for one valid measurement packet.
    bool get_measurement(RPLidarMeasurement* measurement);

    bool reset();
    void set_timeout(uint32_t timeout_ms);

    void print_health(RPLidarHealth* health);
    const char* get_health_status_string(uint8_t status);

private:
    HardwareSerial* _serial;
    bool     _scanning;
    uint32_t _timeout_ms;

    bool _send_command(uint8_t cmd);
    // Reads and validates the 7-byte response descriptor.
    // Returns true and fills *ans_type with byte[6] if sync bytes match.
    bool _read_response_descriptor(uint8_t* ans_type, uint32_t* data_len);
    bool _read_bytes(uint8_t* buf, uint32_t len, uint32_t timeout_ms = 0);
    void _flush();
    bool _parse_scan_packet(const uint8_t* buf, RPLidarMeasurement* m);
};

#endif
