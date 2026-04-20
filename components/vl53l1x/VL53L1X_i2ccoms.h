/**
 * @file  VL53L1X_i2ccoms.h
 * @brief I2C platform interface — implemented via ESPHome I2C (no Arduino/Wire)
 */

#ifndef _VL53L1X_I2CCOMS_H_
#define _VL53L1X_I2CCOMS_H_

#include "vl53l1_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

int8_t i2c_init();

int8_t i2c_write_multi(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint8_t      *pdata,
        uint32_t      count);

int8_t i2c_read_multi(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint8_t      *pdata,
        uint32_t      count);

int8_t i2c_write_byte(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint8_t       data);

int8_t i2c_write_word(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint16_t      data);

int8_t i2c_write_Dword(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint32_t      data);

int8_t i2c_read_byte(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint8_t      *pdata);

int8_t i2c_read_word(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint16_t     *pdata);

int8_t i2c_read_Dword(
        uint8_t       deviceAddress,
        uint16_t      registerAddress,
        uint32_t     *pdata);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
// C++ binding: must be called once before any sensor I/O, passing the
// ESPHome I2CDevice instance that owns this sensor's bus slot.
namespace esphome { namespace i2c { class I2CDevice; } }
void vl53l1x_i2c_set_device(esphome::i2c::I2CDevice *dev);
#endif

#endif
