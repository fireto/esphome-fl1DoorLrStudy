/**
 * VL53L1X I2C platform layer — ESPHome native implementation.
 *
 * Replaces the original Arduino Wire-based VL53L1X_i2ccoms.cpp with calls
 * to ESPHome's I2C component (works with both arduino and esp-idf frameworks).
 *
 * The sensor uses 16-bit register addresses throughout, so we use
 * read_register16() / write_register16() which handle the big-endian address
 * bytes and the repeated-start sequence automatically.
 */

#include "VL53L1X_i2ccoms.h"
#include "vl53l1_error_codes.h"
#include "esphome/components/i2c/i2c.h"
#include <cstring>

// Module-level pointer to the ESPHome I2CDevice owning this sensor.
// Set exactly once during VL53L1X::setup() before any ranging operations.
static esphome::i2c::I2CDevice *g_vl53l1x_i2c = nullptr;

void vl53l1x_i2c_set_device(esphome::i2c::I2CDevice *dev) {
    g_vl53l1x_i2c = dev;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static inline int8_t to_vl53_err(esphome::i2c::ErrorCode err) {
    return (err == esphome::i2c::ERROR_OK) ? VL53L1_ERROR_NONE
                                           : VL53L1_ERROR_CONTROL_INTERFACE;
}

// ---------------------------------------------------------------------------
// Platform C API
// ---------------------------------------------------------------------------

int8_t i2c_init() {
    // ESPHome I2C bus is already initialised by the i2c: component.
    return VL53L1_ERROR_NONE;
}

int8_t i2c_write_multi(uint8_t /*deviceAddress*/, uint16_t registerAddress,
                       uint8_t *pdata, uint32_t count) {
    if (!g_vl53l1x_i2c) return VL53L1_ERROR_CONTROL_INTERFACE;
    return to_vl53_err(
        g_vl53l1x_i2c->write_register16(registerAddress,
                                         const_cast<const uint8_t *>(pdata),
                                         count));
}

int8_t i2c_read_multi(uint8_t /*deviceAddress*/, uint16_t registerAddress,
                      uint8_t *pdata, uint32_t count) {
    if (!g_vl53l1x_i2c) return VL53L1_ERROR_CONTROL_INTERFACE;
    return to_vl53_err(
        g_vl53l1x_i2c->read_register16(registerAddress, pdata, count));
}

int8_t i2c_write_byte(uint8_t deviceAddress, uint16_t registerAddress,
                      uint8_t data) {
    return i2c_write_multi(deviceAddress, registerAddress, &data, 1);
}

int8_t i2c_write_word(uint8_t deviceAddress, uint16_t registerAddress,
                      uint16_t data) {
    uint8_t buf[2] = {static_cast<uint8_t>(data >> 8),
                      static_cast<uint8_t>(data & 0xFF)};
    return i2c_write_multi(deviceAddress, registerAddress, buf, 2);
}

int8_t i2c_write_Dword(uint8_t deviceAddress, uint16_t registerAddress,
                       uint32_t data) {
    uint8_t buf[4] = {static_cast<uint8_t>(data >> 24),
                      static_cast<uint8_t>(data >> 16),
                      static_cast<uint8_t>(data >> 8),
                      static_cast<uint8_t>(data & 0xFF)};
    return i2c_write_multi(deviceAddress, registerAddress, buf, 4);
}

int8_t i2c_read_byte(uint8_t deviceAddress, uint16_t registerAddress,
                     uint8_t *data) {
    return i2c_read_multi(deviceAddress, registerAddress, data, 1);
}

int8_t i2c_read_word(uint8_t deviceAddress, uint16_t registerAddress,
                     uint16_t *data) {
    uint8_t buf[2] = {};
    int8_t r = i2c_read_multi(deviceAddress, registerAddress, buf, 2);
    *data = (static_cast<uint16_t>(buf[0]) << 8) | buf[1];
    return r;
}

int8_t i2c_read_Dword(uint8_t deviceAddress, uint16_t registerAddress,
                      uint32_t *data) {
    uint8_t buf[4] = {};
    int8_t r = i2c_read_multi(deviceAddress, registerAddress, buf, 4);
    *data = (static_cast<uint32_t>(buf[0]) << 24) |
            (static_cast<uint32_t>(buf[1]) << 16) |
            (static_cast<uint32_t>(buf[2]) << 8)  |
             static_cast<uint32_t>(buf[3]);
    return r;
}
