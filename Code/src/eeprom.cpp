/*
 * eeprom.cpp - driver EEPROM I2C 24Cxx.
 * - Write dipecah per batas page dan per buffer Wire (maks 30 byte data).
 * - Setelah tiap page ditulis: ACK polling sampai EEPROM selesai (siklus tulis ~5 ms).
 * - Alamat 1 byte (24C02..24C16) hanya aman untuk alamat < 256 (blok setting kecil di alamat 0).
 */
#include "eeprom.h"
#include "config.h"
#include <Wire.h>

#if EEPROM_ON_I2C2
static TwoWire s_bus(EEPROM_SDA, EEPROM_SCL);
#define EEPROM_WIRE s_bus
#else
#define EEPROM_WIRE Wire
#endif

void eepromInit()
{
#if EEPROM_ON_I2C2
  EEPROM_WIRE.begin();
  EEPROM_WIRE.setClock(400000);
#endif
}

bool eepromPresent()
{
  EEPROM_WIRE.beginTransmission(EEPROM_I2C_ADDR);
  return EEPROM_WIRE.endTransmission() == 0;
}

static bool ackPoll()
{
  const uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < EEPROM_WRITE_TIMEOUT_MS) {
    EEPROM_WIRE.beginTransmission(EEPROM_I2C_ADDR);
    if (EEPROM_WIRE.endTransmission() == 0) return true;
  }
  return false;
}

static void beginAddr(uint16_t addr)
{
  EEPROM_WIRE.beginTransmission(EEPROM_I2C_ADDR);
#if EEPROM_ADDR_BYTES == 2
  EEPROM_WIRE.write((uint8_t)(addr >> 8));
#endif
  EEPROM_WIRE.write((uint8_t)(addr & 0xFF));
}

bool eepromWrite(uint16_t addr, const uint8_t* data, size_t len)
{
  while (len) {
    size_t room = EEPROM_PAGE_SIZE - (addr % EEPROM_PAGE_SIZE);   // sisa byte sampai batas page
    size_t n = (len < room) ? len : room;
    if (n > 30) n = 30;                                           // buffer Wire 32 byte - alamat

    beginAddr(addr);
    EEPROM_WIRE.write(data, n);
    if (EEPROM_WIRE.endTransmission() != 0) return false;
    if (!ackPoll()) return false;

    addr += (uint16_t)n;
    data += n;
    len  -= n;
  }
  return true;
}

bool eepromRead(uint16_t addr, uint8_t* data, size_t len)
{
  while (len) {
    const size_t n = (len < 32) ? len : 32;

    beginAddr(addr);
    if (EEPROM_WIRE.endTransmission(0) != 0) return false;        // repeated start
    if (EEPROM_WIRE.requestFrom((uint8_t)EEPROM_I2C_ADDR, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) data[i] = (uint8_t)EEPROM_WIRE.read();

    addr += (uint16_t)n;
    data += n;
    len  -= n;
  }
  return true;
}
