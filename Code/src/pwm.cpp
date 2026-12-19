/*
 * pwm.cpp - PWM 2 fasa interleaved: HIN di TIM2, LIN di TIM3, dead-time firmware.
 *
 * ===================== PERINGATAN KESELAMATAN =====================
 * - SLM21867 TIDAK punya dead-time dan TIDAK punya interlock anti-shoot-through
 *   (HIN dan LIN independen, output in-phase dengan input). Seluruh dead-time
 *   ada di modul ini. TIM2/TIM3 tidak punya CHxN, dead-time generator, atau
 *   break input, jadi tidak ada penguncian hardware dan tidak ada BKIN untuk OCP.
 * - TIM2 (HIN) dan TIM3 (LIN) dijalankan sinkron (TIM3 slave dari TIM2),
 *   keduanya center-aligned. LIN dibuat sebagai PWM terpisah yang jendelanya
 *   digeser sebesar DEADTIME_TICKS terhadap HIN.
 * - WAJIB cek di osiloskop sebelum power stage diberi tegangan tinggi:
 *     1) HIN dan LIN tidak pernah overlap pada duty ~5% sampai 90%
 *     2) dead-time di kedua edge sama; kalau tidak, atur SYNC_OFFSET_TICKS
 *
 * Antarmuka (pwm.h) tidak bergantung pada timer yang dipakai: kalau suatu saat
 * PCB berpindah ke TIM1 (CHx/CHxN + dead-time hardware), cukup ganti file ini.
 */
#include "pwm.h"
#include "config.h"

static TIM_HandleTypeDef htim2, htim3;
static uint32_t g_arr;                       // ARR TIM2/TIM3
static uint32_t g_dt = DEADTIME_TICKS;       // dead-time (tick), bisa diubah lewat pwmConfigure()
static uint32_t g_timclk = 84000000UL;       // clock timer (Hz)

static uint32_t timerClock()
{
  uint32_t timclk = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_2) timclk *= 2;   // prescaler APB1 != 1
  return timclk;
}

static void timBase(TIM_HandleTypeDef* h, TIM_TypeDef* inst)
{
  h->Instance               = inst;
  h->Init.Prescaler         = 0;
  h->Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
  h->Init.Period            = g_arr;
  h->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  h->Init.RepetitionCounter = 0;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(h);
}

static void timChannel(TIM_HandleTypeDef* h, uint32_t ch, uint32_t mode, uint32_t pulse)
{
  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode     = mode;
  oc.Pulse      = pulse;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(h, &oc, ch);       // juga mengaktifkan preload CCR
}

uint32_t pwmPeriod() { return g_arr; }
uint32_t pwmDeadTicks() { return g_dt; }
float    pwmPeriodSec() { return 2.0f * (float)g_arr / (float)g_timclk; }
float    pwmTickNs()    { return 1.0e9f / (float)timerClock(); }
float    pwmActualKHz(float fswKHz)
{
  const uint32_t clk = timerClock();
  uint32_t arr = (uint32_t)((float)clk / (2000.0f * fswKHz));
  if (arr < 1) arr = 1;
  return (float)clk / (2.0f * (float)arr) / 1000.0f;
}

// CC4E (trigger ADC) tidak disentuh.
void pwmOutputsOn()
{
  TIM3->CCER |= (TIM_CCER_CC2E | TIM_CCER_CC3E);   // LIN2, LIN1
  TIM2->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);   // HIN2, HIN1
}

void pwmOutputsOff()
{
  TIM2->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);  // HIN dulu
  TIM3->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC3E);
}

/*
 * Fasa 1: HIN1 PWM1 CCR=c            -> aktif saat CNT <  c        (pusat di CNT=0)
 *         LIN1 PWM2 CCR=c+DT         -> aktif saat CNT >= c+DT
 * Fasa 2: HIN2 PWM2 CCR=ARR-c        -> aktif saat CNT >= ARR-c    (pusat di CNT=ARR)
 *         LIN2 PWM1 CCR=ARR-c-DT     -> aktif saat CNT <  ARR-c-DT
 * Selisih HIN dan LIN = DT tick di kedua edge dan kedua slope.
 * UDIS menahan update shadow register sehingga keempat CCR (dua timer)
 * dimuat bersamaan pada update event berikutnya.
 */
// Tulis keempat CCR sekaligus (dimuat bersamaan pada update event berikutnya).
static inline void ccrWrite(uint32_t h1, uint32_t l1, uint32_t h2, uint32_t l2)
{
  TIM2->CR1 |= TIM_CR1_UDIS;
  TIM3->CR1 |= TIM_CR1_UDIS;

  TIM2->CCR2 = h1;                                 // HIN1 (PWM1)
  TIM2->CCR1 = h2;                                 // HIN2 (PWM2)
  TIM3->CCR3 = l1;                                 // LIN1 (PWM2)
  TIM3->CCR2 = l2;                                 // LIN2 (PWM1)

  TIM3->CR1 &= ~TIM_CR1_UDIS;
  TIM2->CR1 &= ~TIM_CR1_UDIS;
}

void pwmApply(uint32_t c)
{
  const uint32_t cl = c + g_dt;
  // LIN1: cl > ARR -> selalu off ; LIN2: ARR <= cl -> CCR 0 (PWM1) -> selalu off
  ccrWrite(c, cl, g_arr - c, (g_arr > cl) ? (g_arr - cl) : 0);
}

/*
 * Nilai CCR untuk output konstan (center-aligned, CNT 0..ARR):
 *   PWM1 (aktif saat CNT < CCR)  : CCR = ARR+1 -> selalu HIGH ; CCR = 0     -> selalu LOW
 *   PWM2 (aktif saat CNT >= CCR) : CCR = 0     -> selalu HIGH ; CCR = ARR+1 -> selalu LOW
 * HIN1 = PWM1, LIN1 = PWM2, HIN2 = PWM2, LIN2 = PWM1.
 */
void pwmTestSet(uint8_t mask)
{
  if (mask & (mask - 1)) mask = 0;                 // lebih dari satu bit -> semua LOW
  const uint32_t hi1 = g_arr + 1, lo1 = 0;         // untuk kanal PWM1
  const uint32_t hi2 = 0, lo2 = g_arr + 1;         // untuk kanal PWM2
  ccrWrite((mask & 1) ? hi1 : lo1,                 // HIN1
           (mask & 2) ? hi2 : lo2,                 // LIN1
           (mask & 4) ? hi2 : lo2,                 // HIN2
           (mask & 8) ? hi1 : lo1);                // LIN2
}

void pwmLowSideHold()
{
  // HIN1 (PWM1) CCR=0 -> LOW ; LIN1 (PWM2) CCR=0 -> HIGH ; HIN2 (PWM2) CCR=ARR+1 -> LOW ; LIN2 (PWM1) CCR=ARR+1 -> HIGH
  ccrWrite(0, 0, g_arr + 1, g_arr + 1);
}

void pwmApplyPhases(uint32_t c, uint8_t phases)
{
  const uint32_t cl = c + g_dt;
  ccrWrite((phases & 1) ? c  : 0,                                          // HIN1
           (phases & 1) ? cl : g_arr + 1,                                  // LIN1
           (phases & 2) ? (g_arr - c) : g_arr + 1,                         // HIN2
           (phases & 2) ? ((g_arr > cl) ? (g_arr - cl) : 0) : 0);          // LIN2
}

/*
 * Konfigurasi ulang timer (fsw, dead-time, posisi trigger ADC). Aman dipanggil saat konverter OFF:
 * output dimatikan dulu, timer dihentikan, lalu dijalankan lagi dengan duty 0.
 * JANGAN dipanggil saat RUN atau saat uji driver menggerakkan gate.
 */
void pwmConfigure(uint32_t fswHz, uint32_t dtTicks, uint32_t trigTicks)
{
  pwmOutputsOff();
  TIM2->CR1 &= ~TIM_CR1_CEN;
  TIM3->CR1 &= ~TIM_CR1_CEN;

  g_timclk = timerClock();
  g_arr = g_timclk / (2UL * fswHz);                // center-aligned: f = fclk / (2*ARR)
  g_dt  = dtTicks;
  if (g_dt > g_arr / 4) g_dt = g_arr / 4;          // penjaga: dead-time tidak boleh memakan periode

  timBase(&htim2, TIM2);
  timBase(&htim3, TIM3);

  // Kondisi awal = duty 0
  timChannel(&htim2, TIM_CHANNEL_2, TIM_OCMODE_PWM1, 0);                           // HIN1
  timChannel(&htim2, TIM_CHANNEL_1, TIM_OCMODE_PWM2, g_arr);                       // HIN2
  timChannel(&htim3, TIM_CHANNEL_3, TIM_OCMODE_PWM2, g_dt);                        // LIN1
  timChannel(&htim3, TIM_CHANNEL_2, TIM_OCMODE_PWM1, g_arr - g_dt);                // LIN2
  timChannel(&htim3, TIM_CHANNEL_4, TIM_OCMODE_PWM1, trigTicks);                   // trigger ADC (tanpa pin)

  // Sinkronisasi: TIM2 master (TRGO = enable), TIM3 slave trigger mode via ITR1 (= TIM2)
  TIM2->CR2  = (TIM2->CR2 & ~TIM_CR2_MMS) | TIM_CR2_MMS_0;
  TIM2->SMCR |= TIM_SMCR_MSM;
  TIM3->SMCR = (TIM3->SMCR & ~(TIM_SMCR_TS | TIM_SMCR_SMS))
             | TIM_SMCR_TS_0 | TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1;

  TIM2->EGR = 1u;                                  // UG: muat ARR dan CCR (preload) selagi berhenti
  TIM3->EGR = 1u;
  TIM2->CNT = 0;
  TIM3->CNT = SYNC_OFFSET_TICKS;
  TIM3->CCER |= TIM_CCER_CC4E;                     // trigger ADC aktif (PB1 tidak dikonfigurasi, tidak ada pin)

  TIM2->CR1 |= TIM_CR1_CEN;                        // TIM3 ikut start lewat trigger; output gate masih OFF
}

void pwmInit()
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  // Pin gate: AF, pull-down. Sebelum CCxE aktif, sinyal timer = 0 -> pin LOW.
  GPIO_InitTypeDef g = {0};
  g.Mode  = GPIO_MODE_AF_PP;
  g.Pull  = GPIO_PULLDOWN;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF1_TIM2;  g.Pin = GPIO_PIN_0 | GPIO_PIN_1;   // PA0 CH1, PA1 CH2
  HAL_GPIO_Init(GPIOA, &g);
  g.Alternate = GPIO_AF2_TIM3;  g.Pin = GPIO_PIN_7;                // PA7 CH2
  HAL_GPIO_Init(GPIOA, &g);
  g.Alternate = GPIO_AF2_TIM3;  g.Pin = GPIO_PIN_0;                // PB0 CH3
  HAL_GPIO_Init(GPIOB, &g);

  pwmConfigure(FSW_HZ, DEADTIME_TICKS, ADC_TRIG_TICKS);            // default config.h; nilai EEPROM diterapkan kemudian
}