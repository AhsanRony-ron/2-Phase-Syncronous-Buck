#pragma once
#include <Arduino.h>

// Driver EEPROM I2C 24Cxx (blocking). Panggil HANYA dari loop(), tidak dari ISR.
// Bus dipilih lewat EEPROM_ON_I2C2 di config.h.

void eepromInit();                                              // perlu hanya untuk bus I2C2 terpisah
bool eepromPresent();                                           // true kalau EEPROM menjawab (ACK)
bool eepromRead(uint16_t addr, uint8_t* data, size_t len);
bool eepromWrite(uint16_t addr, const uint8_t* data, size_t len);   // page-aware + ack polling
