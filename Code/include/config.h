#pragma once
/*
 * config.h - semua konfigurasi dan pin dalam satu tempat.
 *
 * Pin gate (sesuai PCB):
 *   Fasa 1: HIN1 PA1 (TIM2_CH2, AF1)   LIN1 PB0 (TIM3_CH3, AF2)
 *   Fasa 2: HIN2 PA0 (TIM2_CH1, AF1)   LIN2 PA7 (TIM3_CH2, AF2)
 * Sensor : VOUT PA3 (ADC1_IN3), VIN PA2 (ADC1_IN2)
 * OLED   : SCL PB8, SDA PB9 (I2C1)
 * Encoder: A = PB5, B = PB6, tombol = PB7
 */
#include <Arduino.h>

/* ---------------------------- PWM ---------------------------- */
// Nilai di bagian PWM / Mode open-loop / Proteksi / Kontrol di bawah = DEFAULT. Nilai aktif ada di menu
// (disimpan di EEPROM): fsw, dead-time, trigger ADC, batas duty, slew, proteksi, dst.
#define FSW_HZ            150000UL      // frekuensi switching per fasa
#define DEADTIME_TICKS    20            // x 11.9 ns (84 MHz) = ~238 ns. Titik awal konservatif, turunkan setelah ukur Vgs
#define SYNC_OFFSET_TICKS 0             // koreksi selisih start TIM3 terhadap TIM2 (cek di scope)
#define ADC_TRIG_TICKS    2             // posisi trigger ADC (TIM3 CH4), dekat pusat pulsa fasa 1
#define DUTY_MAX          0.90f         // batas duty (bootstrap perlu waktu low-side)
#define DUTY_SLEW         0.01f         // batas perubahan duty per periode PWM

/* ---------------------------- Mode open-loop (uji awal) ---------------------------- */
// Duty diatur langsung dari encoder, TANPA feedback tegangan. Proteksi OVP/UVLO tetap aktif,
// tapi tidak ada pembatas arus. Pakai Vin rendah, beban resistif, dan batas arus di power supply.
#define OL_DUTY_MAX       0.60f         // batas duty di mode open-loop
#define OL_DUTY_STEP      0.005f        // duty per detent encoder (0.5 %)
#define OL_RAMP_PER_S     0.25f         // laju naik/turun duty (25 % per detik)

/* ---------------------------- Sensor ---------------------------- */
#define ADC_VREF          3.300f        // ukur tegangan 3V3 sebenarnya
#define VOUT_RATIO        ((30.0f + 3.3f) / 3.3f)     
#define VIN_RATIO         ((100.0f + 10.0f) / 10.0f)   

/* ---------------------------- Setpoint ---------------------------- */
#define VSET_DEFAULT      5.0f
#define VSET_MIN          1.0f
#define VSET_MAX          16.0f
#define VSET_STEP         0.1f          // V per detent encoder
#define ENC_STEPS_PER_DETENT 4          // EC11 umumnya 4 (ada yang 2)

/* ---------------------------- Proteksi software ---------------------------- */
// Tanpa BKIN di versi TIM2/TIM3, pasang proteksi arus di hardware.
#define VOUT_OVP          17.5f
#define VIN_OVP           30.0f
#define VIN_MIN_ON        8.0f
#define VIN_MIN_OFF       7.0f

/* ---------------------------- Kontrol (nilai DEFAULT) ---------------------------- */
// Nilai ini dipakai kalau EEPROM kosong / rusak / tidak ada.
// Nilai aktif bisa diubah dari menu EEPROM dan disimpan.
#define SOFTSTART_VPS     100.0f        // V/detik ramp Vref
#define KP                0.005f        // duty per Volt  (titik awal, TUNING)
#define KI                50.0f         // duty per (Volt*detik)
#define INTEG_LIMIT       0.15f
#define CTRL_DIV          4        // kontrol dihitung tiap CTRL_DIV periode PWM (ADC dirata-rata); menurunkan beban ISR
#define LS_HOLD_V         0.5f     // saat OFF, sisi bawah (LIN) ditahan ON selama Vout di bawah ini (V); 0 = mati
#define DUTY_DITHER       1        // 1 = dithering duty di closed-loop (hilangkan limit cycle/bunyi); 0 = mati
#define INTEG_DEADBAND_V  0.0f     // integrator berhenti jika |error| < nilai ini (V). 0 = mati

/* ---------------------------- Mode TEST driver (bench) ---------------------------- */
// Uji driver/dead-time dengan multimeter. Hanya jalan kalau Vin TIDAK tersambung.
#define TEST_VIN_MAX       20.0f         // V. Vin terbaca di atas ini -> uji ditolak / langsung dimatikan
#define BENCH_REFRESH_MS   10           // uji HIN: interval pengisian ulang bootstrap
#define BENCH_REFRESH_US   300          // lama LIN menyala untuk mengisi bootstrap
#define BENCH_PAUSE_US     50           // jeda semua-LOW antar perubahan pola (>> 1 periode PWM)

/* ---------------------------- Pin non-PWM ---------------------------- */
#define ENC_A             PB5
#define ENC_B             PB6
#define ENC_SW            PB7
#define OLED_SDA          PB9
#define OLED_SCL          PB8

/* ---------------------------- Tombol / menu ---------------------------- */
#define MENU_HOLD_MS      1000          // tahan tombol: masuk menu (di halaman awal) / simpan (di menu)

/* ---------------------------- EEPROM I2C ---------------------------- */
#define EEPROM_ON_I2C2     1       // 1 = EEPROM di bus terpisah (bukan bus OLED)
#define EEPROM_SDA         PB3     // SDA I2C2 dari PCB-mu
#define EEPROM_SCL         PB10    // SCL I2C2 dari PCB-mu
#define EEPROM_I2C_ADDR    0x50         // A0..A2 ke GND -> 0x50
#define EEPROM_ADDR_BYTES  2            // 2 untuk 24C32 dan lebih besar; 1 untuk 24C02..24C16
#define EEPROM_PAGE_SIZE   8            // 8 aman untuk semua tipe (24C32/64 aslinya 32, maks 30 dipakai di driver)
#define EEPROM_BASE_ADDR   0x0000       // alamat awal blok setting
#define EEPROM_WRITE_TIMEOUT_MS 20      // batas waktu ack-polling setelah menulis page
