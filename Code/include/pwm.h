#pragma once
#include <Arduino.h>

// Timer berjalan, output gate masih OFF (pin LOW).
void     pwmInit();

// Konfigurasi ulang fsw (Hz), dead-time (tick), dan posisi trigger ADC (tick). Hanya saat konverter OFF
// dan uji driver tidak berjalan. Mematikan output, menghentikan lalu menjalankan ulang timer.
void     pwmConfigure(uint32_t fswHz, uint32_t dtTicks, uint32_t trigTicks);

// Penahan sisi bawah: HIN1/HIN2 tetap LOW, LIN1/LIN2 tetap HIGH (tidak ada switching, tidak mungkin shoot-through).
// Panggil saat timer berjalan lalu pwmOutputsOn(). Untuk keluar: pwmOutputsOff() dan tunggu >= 2 periode sebelum PWM.
void     pwmLowSideHold();

uint32_t pwmDeadTicks();                 // dead-time aktif (tick)
float    pwmPeriodSec();                 // periode PWM aktual (detik)
float    pwmTickNs();                    // durasi 1 tick (ns)
float    pwmActualKHz(float fswKHz);     // fsw aktual setelah ARR dibulatkan (untuk tampilan menu)

// ARR timer (tick per setengah periode, 280 pada 84 MHz / 150 kHz).
uint32_t pwmPeriod();

// Set duty: c = tick on-time high-side (0..ARR). Keempat CCR dimuat atomik.
void     pwmApply(uint32_t c);

// Aktifkan / matikan keempat output gate.
void     pwmOutputsOn();
void     pwmOutputsOff();

// ---- Khusus mode TEST driver (jangan dipanggil dari ISR kontrol) ----
// Output statis. mask: bit0 = HIN1, bit1 = LIN1, bit2 = HIN2, bit3 = LIN2.
// Lebih dari satu bit -> semua LOW (HIN dan LIN tidak pernah menyala bersamaan).
void     pwmTestSet(uint8_t mask);
// PWM dengan on-time c (tick) hanya di fasa terpilih (bit0 = fasa 1, bit1 = fasa 2), dead-time tetap.
void     pwmApplyPhases(uint32_t c, uint8_t phases);