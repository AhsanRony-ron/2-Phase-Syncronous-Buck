/*
 * 2-phase synchronous interleaved buck - STM32F401 Blackpill (stm32duino)
 *
 *   config.h   : konfigurasi, pin, batas proteksi, nilai default parameter
 *   pwm.*      : TIM2 (HIN) + TIM3 (LIN), dead-time firmware
 *   control.*  : ADC injected + ISR kontrol voltage-mode + proteksi
 *   eeprom.*   : driver EEPROM I2C 24Cxx
 *   settings.* : parameter yang bisa disimpan (Kp, Ki, fsw, dead-time, batas duty, proteksi, dst)
 *   ui.*       : encoder, tombol, menu EEPROM, OLED, monitor USB
 *
 * STATUS: belum diuji di hardware. Baca peringatan keselamatan di pwm.cpp
 * sebelum memberi tegangan ke power stage.
 */
#include <Arduino.h>
#include "pwm.h"
#include "control.h"
#include "settings.h"
#include "ui.h"

void setup()
{
  pwmInit();            // pertama: pin gate LOW, timer jalan, output OFF
  uiInit();             // pin, I2C + OLED, Serial USB
  settingsInit();       // baca EEPROM (Wire sudah siap) SEBELUM ISR kontrol jalan
  controlInit();        // mulai ISR kontrol (output tetap OFF sampai tombol ditekan)
  controlApplyConfig(); // terapkan fsw / dead-time / trigger ADC dari EEPROM (timer dijalankan ulang, output OFF)
  uiShowBootStatus();
}

void loop()
{
  uiTask();
}