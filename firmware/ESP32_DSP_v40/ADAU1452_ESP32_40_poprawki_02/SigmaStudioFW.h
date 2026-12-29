#ifndef SIGMASTUDIOFW_MIN_H
#define SIGMASTUDIOFW_MIN_H

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

// WAŻNE: "const" -> dane z exportu lądują w FLASH zamiast w RAM
typedef const uint8_t ADI_REG_TYPE;

// Implementowane w .ino:
extern bool sigma_write_block(uint16_t addr, const uint8_t* data, size_t len);
extern void sigma_delay_ms(const uint8_t* pData, size_t len);

// Export ADI wywołuje te makra:
#define SIGMA_WRITE_REGISTER_BLOCK(dev, address, length, pData) \
  sigma_write_block((uint16_t)(address), (const uint8_t*)(pData), (size_t)(length))

#define SIGMA_WRITE_DELAY(dev, length, pData) \
  sigma_delay_ms((const uint8_t*)(pData), (size_t)(length))

// (czasem export tego wymaga)
#define SIGMA2_I2C 1

#endif