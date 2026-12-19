#pragma once
#include <Arduino.h>

// Mode TEST driver: uji dengan multimeter, TANPA Vin tersambung (Vin terbaca < TEST_VIN_MAX).
// Pilih uji dengan encoder, klik pendek = mulai/berhenti. Semua dipanggil dari loop().
//
// Nama pin (dari firmware): HO1/LO1 = HIN1 (PA1) / LIN1 (PB0) fasa 1,  HO2/LO2 = HIN2 (PA0) / LIN2 (PA7) fasa 2.
// SW1/SW2 = switch node fasa 1/2.

uint8_t     benchCount();
const char* benchName(uint8_t id);
const char* benchHint1(uint8_t id);       // petunjuk pengukuran, baris 1
const char* benchHint2(uint8_t id);       // baris 2, nullptr untuk uji PWM (tampilkan benchExpectedSum())

void        benchSelect(int32_t id);      // di-clamp; diabaikan saat uji berjalan
uint8_t     benchSelected();

bool        benchStart();                 // false: bukan mode TEST, FAULT, atau Vin terdeteksi
void        benchStop();
bool        benchRunning();
void        benchTask();                  // panggil sering dari loop(): pengisian ulang bootstrap uji HIN

// Hasil yang diharapkan untuk uji PWM:  V(HO)/VB + V(LO)/VCC = 1 - DEADTIME_TICKS/ARR
// (berlaku untuk duty berapa pun selama LIN tidak terpotong).
float       benchExpectedSum();
