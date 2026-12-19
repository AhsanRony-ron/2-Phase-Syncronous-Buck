#pragma once
#include <Arduino.h>

// Parameter yang bisa diatur dari menu dan disimpan di EEPROM.
// Semua field float (menu dan EEPROM generik). 6 field pertama = format versi 1 (untuk migrasi).
struct Settings {
  float vset;        // V, setpoint awal
  float kp;          // duty per Volt
  float ki;          // duty per (Volt*detik)
  float softstart;   // V/detik
  float calVout;     // pengali kalibrasi VOUT (1.000 = tanpa koreksi)
  float calVin;      // pengali kalibrasi VIN
  // ---- PWM (berlaku setelah simpan; konverter harus OFF) ----
  float fswKHz;      // frekuensi switching per fasa (kHz); ARR dibulatkan ke bilangan bulat
  float deadTicks;   // dead-time dalam tick timer (1 tick = 1/84 MHz = 11.9 ns)
  float adcTrig;     // posisi trigger ADC (tick dari tepi periode, TIM3 CC4)
  // ---- Kontrol ----
  float dutyMax;     // batas duty closed-loop
  float dutySlew;    // batas perubahan duty per periode PWM
  float integLim;    // batas integrator (duty)
  float dither;      // 1 = dithering duty di closed-loop, 0 = mati
  float deadband;    // V; integrator berhenti kalau |error| lebih kecil (0 = mati)
  // ---- Open-loop ----
  float olDutyMax;   // batas duty open-loop
  float olRamp;      // laju naik/turun duty open-loop (per detik)
  // ---- Proteksi ----
  float voutOvp;     // V
  float vinOvp;      // V
  float vinMinOn;    // V; konverter boleh start di atas ini, berhenti di bawah (nilai - 1 V)
  float testVin;     // V; mode TEST menolak/mematikan uji kalau Vin terbaca di atas ini
  // ---- Ditambahkan di versi 3 ----
  float ctlDiv;      // kontrol dihitung tiap N periode PWM (1..8); ADC dirata-rata, beban ISR turun ~N kali
  float lsHold;      // V; saat OFF, LIN ditahan ON selama Vout < nilai ini (menahan Vout di 0 V). 0 = mati
};

enum SettingsStatus : uint8_t {
  CFG_LOADED    = 0,   // dibaca dari EEPROM, CRC valid
  CFG_DEFAULT   = 1,   // EEPROM ada tapi kosong/rusak -> pakai default config.h
  CFG_NO_EEPROM = 2    // EEPROM tidak menjawab -> pakai default config.h
};

// Deskripsi tiap parameter untuk menu dan clamp.
struct SettingLimits {
  float Settings::* field;
  const char*       name;
  float             minv, maxv, step;
  uint8_t           decimals;
};
extern const SettingLimits kSettingList[];
extern const uint8_t       kSettingCount;

// Parameter aktif (dibaca ISR kontrol). Hanya diubah dari loop() saat konverter tidak RUN.
extern Settings g_cfg;

void           settingsDefaults(Settings& s);
void           settingsClamp(Settings& s);
void           settingsInit();                  // baca EEPROM (Wire harus sudah siap); set g_vset
SettingsStatus settingsStatus();
bool           settingsSave(const Settings& s); // clamp + tulis + verifikasi baca ulang; sukses -> g_cfg = s