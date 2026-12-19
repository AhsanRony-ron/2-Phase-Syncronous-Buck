/*
 * bench.cpp - uji driver gate dengan multimeter (mode TEST).
 *
 * Urutan keselamatan:
 *  - Hanya bisa mulai kalau Vin terbaca < testVin di menu (controlTestArm). Kalau Vin muncul saat uji
 *    berjalan, ISR kontrol mematikan semua output (FLT_TESTVIN).
 *  - Setiap perubahan pola selalu lewat keadaan semua-LOW selama BENCH_PAUSE_US (jauh lebih lama dari
 *    satu periode PWM), sehingga HIN dan LIN tidak pernah menyala bersamaan, juga untuk uji statis.
 *  - Uji statis hanya menyalakan SATU output.
 *
 * Uji HIN: driver SLM21867 menahan HO tinggi memakai muatan bootstrap yang bocor ~60 uA (IQBS) dan
 * mati otomatis di bawah UVLO (~5.75 V) tanpa menyala lagi sebelum tepi naik HIN berikutnya. Karena
 * itu HIN statis murni tidak bisa diukur dengan multimeter kalau C bootstrap kecil. Solusinya:
 * tiap BENCH_REFRESH_MS, HIN dimatikan sebentar, LIN sefasa dinyalakan BENCH_REFRESH_US untuk mengisi
 * C bootstrap (SW ditarik ke GND), lalu HIN dinyalakan lagi. Rata-rata DC pada HO-SW sedikit di
 * bawah VB (sekitar 10.5-11 V).
 */
#include "bench.h"
#include "config.h"
#include "control.h"
#include "pwm.h"

enum Kind : uint8_t { K_STATIC = 0, K_HIN_REFRESH = 1, K_PWM = 2 };

struct Test {
  const char* name;
  Kind        kind;
  uint8_t     arg;      // K_STATIC: mask output ; K_HIN_REFRESH: mask HIN ; K_PWM: bit fasa
  const char* h1;
  const char* h2;
};

static const Test kTests[] = {
  { "LIN1 statis",    K_STATIC,      2, "Ukur LO1 - GND",    "harus ~VCC (12V)" },
  { "LIN2 statis",    K_STATIC,      8, "Ukur LO2 - GND",    "harus ~VCC (12V)" },
  { "HIN1 + refresh", K_HIN_REFRESH, 1, "Ukur HO1 - SW1",    "harus ~10.5-11V"  },
  { "HIN2 + refresh", K_HIN_REFRESH, 4, "Ukur HO2 - SW2",    "harus ~10.5-11V"  },
  { "PWM50 fasa 1",   K_PWM,         1, "HO/VB + LO/VCC =",  nullptr },
  { "PWM50 fasa 2",   K_PWM,         2, "HO/VB + LO/VCC =",  nullptr },
  { "PWM50 2 fasa",   K_PWM,         3, "HO/VB + LO/VCC =",  nullptr },
};
static const uint8_t kCount = (uint8_t)(sizeof(kTests) / sizeof(kTests[0]));

static uint8_t  s_sel = 0;
static uint32_t s_tRefresh = 0;

uint8_t     benchCount()            { return kCount; }
const char* benchName(uint8_t id)   { return kTests[id < kCount ? id : 0].name; }
const char* benchHint1(uint8_t id)  { return kTests[id < kCount ? id : 0].h1; }
const char* benchHint2(uint8_t id)  { return kTests[id < kCount ? id : 0].h2; }
uint8_t     benchSelected()         { return s_sel; }
bool        benchRunning()          { return controlTestRunning(); }

void benchSelect(int32_t id)
{
  if (benchRunning()) return;
  if (id < 0) id = 0;
  if (id > (int32_t)kCount - 1) id = (int32_t)kCount - 1;
  s_sel = (uint8_t)id;
}

float benchExpectedSum()
{
  return 1.0f - (float)pwmDeadTicks() / (float)pwmPeriod();
}

// Isi ulang bootstrap fasa dari `hin`, lalu HIN menyala lagi. Selalu lewat keadaan semua-LOW.
static void bootstrapPulse(uint8_t hin)
{
  const uint8_t lin = (uint8_t)(hin << 1);        // HIN1 (bit0) -> LIN1 (bit1), HIN2 (bit2) -> LIN2 (bit3)
  pwmTestSet(0);   delayMicroseconds(BENCH_PAUSE_US);
  pwmTestSet(lin); delayMicroseconds(BENCH_REFRESH_US);
  pwmTestSet(0);   delayMicroseconds(BENCH_PAUSE_US);
  pwmTestSet(hin);
}

bool benchStart()
{
  if (!controlTestArm()) return false;

  const Test& t = kTests[s_sel];
  pwmTestSet(0);                                  // pola semua-LOW berlaku dulu (output masih nonaktif)
  delayMicroseconds(BENCH_PAUSE_US);
  pwmOutputsOn();

  switch (t.kind) {
    case K_STATIC:      pwmTestSet(t.arg); break;
    case K_HIN_REFRESH: bootstrapPulse(t.arg); s_tRefresh = millis(); break;
    default:            pwmApplyPhases(pwmPeriod() / 2, t.arg); break;     // duty 50 %
  }
  return true;
}

void benchStop()
{
  controlTestDisarm();
  pwmOutputsOff();
  pwmTestSet(0);
}

void benchTask()
{
  if (!benchRunning()) return;
  const Test& t = kTests[s_sel];
  if (t.kind != K_HIN_REFRESH) return;
  if ((uint32_t)(millis() - s_tRefresh) < BENCH_REFRESH_MS) return;
  s_tRefresh = millis();
  bootstrapPulse(t.arg);
}