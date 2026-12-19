#pragma once

// Encoder, tombol, OLED (halaman utama + menu EEPROM), dan monitor USB sederhana.
// Semua dipanggil dari konteks non-ISR.
void uiInit();             // pin, EXTI encoder, I2C + OLED, Serial USB
void uiShowBootStatus();   // tampilkan hasil baca EEPROM sebentar (panggil setelah settingsInit)
void uiTask();             // panggil dari loop()
