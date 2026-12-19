#pragma once
#include <Arduino.h>

enum : uint8_t { ST_OFF = 0, ST_RUN = 1, ST_FAULT = 2 };
enum : uint8_t { FLT_OVP = 1, FLT_VIN = 2, FLT_TESTVIN = 4 };   // FLT_TESTVIN: Vin muncul saat uji driver
enum : uint8_t { MODE_CLOSED = 0, MODE_OPEN = 1, MODE_TEST = 2 };

// Telemetri dan status (ditulis oleh ISR kontrol, dibaca oleh UI).
extern volatile float   g_vout, g_vin, g_duty, g_vset, g_dset;   // g_dset = duty yang diminta (mode open-loop)
extern volatile uint8_t g_state, g_fault;

// Inisialisasi ADC dan mulai ISR kontrol (output tetap OFF sampai di-enable).
// Parameter kontrol (Kp, Ki, soft-start, kalibrasi) dibaca dari g_cfg (settings.h).
void controlInit();

// Terapkan parameter PWM dari g_cfg (fsw, dead-time, trigger ADC). Dipanggil setelah settingsInit()
// dan setelah menyimpan di menu. Ditolak (false) saat RUN atau uji driver berjalan.
bool controlApplyConfig();

// Diagnostik ISR: siklus CPU terbanyak yang dipakai satu panggilan ISR sejak panggilan terakhir dengan reset=true,
// dan jumlah siklus CPU dalam satu periode PWM. Kalau max mendekati periode, loop() kekurangan CPU (OLED lag, tombol macet).
uint32_t controlIsrCycMax(bool reset);
uint32_t controlPeriodCycles();
bool     controlLsHold();           // true = sisi bawah sedang ditahan ON (konverter OFF, Vout rendah)

// Setpoint tegangan, otomatis di-clamp ke VSET_MIN..VSET_MAX.
void controlSetVset(float v);

// Tombol: saat FAULT -> clear fault; selain itu toggle start/stop.
void controlButtonPress();

// Matikan permintaan start (dipakai saat masuk menu supaya konverter tidak bisa menyala sendiri).
void controlDisable();

// Mode: MODE_CLOSED (PI tegangan), MODE_OPEN (duty langsung dari g_dset, tanpa feedback),
// MODE_TEST (uji driver dengan multimeter, lihat bench.h; ISR tidak menggerakkan output).
// Selalu mulai di MODE_CLOSED setelah reset (tidak disimpan di EEPROM).
// controlSetMode() ditolak saat RUN atau uji berjalan; setiap ganti mode g_dset kembali 0.
uint8_t controlMode();
void controlSetMode(uint8_t mode);
void controlSetDuty(float d);        // di-clamp 0..olDutyMax

// Mode TEST: "armed" = uji sedang menggerakkan gate. controlTestArm() ditolak kalau mode bukan
// TEST, state FAULT/RUN, atau Vin terbaca > testVin. Kalau Vin muncul saat armed,
// ISR langsung mematikan semua output dan masuk FAULT (FLT_TESTVIN).
bool controlTestArm();
void controlTestDisarm();
bool controlTestRunning();