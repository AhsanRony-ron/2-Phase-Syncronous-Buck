/*
 * control.cpp - ADC injected (di-trigger timer) + ISR kontrol voltage-mode.
 * Feed-forward (Vref/Vin) + PI, soft-start, OVP/UVLO, rate limit duty.
 * Semua parameter (Kp, Ki, batas duty, proteksi, dst) dibaca dari g_cfg (bisa diubah dari menu EEPROM).
 * Parameter PWM (fsw, dead-time, trigger ADC) diterapkan lewat controlApplyConfig().
 */
#include <math.h>
#include "control.h"
#include "config.h"
#include "pwm.h"
#include "settings.h"
#include "control_math.h"

volatile float   g_vout = 0, g_vin = 0, g_duty = 0;
volatile float   g_vset = VSET_DEFAULT;
volatile float   g_dset = 0.0f;
volatile uint8_t g_state = ST_OFF;
volatile uint8_t g_fault = 0;
static volatile bool s_enable = false;
static volatile uint8_t s_mode = MODE_CLOSED;
static volatile bool s_testRun = false;

static float s_ts = 1.0f / (float)FSW_HZ;     // periode PWM aktual (detik), diisi controlApplyConfig()
#define TS                s_ts
static const float K_VOUT_BASE = ADC_VREF / 4095.0f * VOUT_RATIO;
static const float K_VIN_BASE  = ADC_VREF / 4095.0f * VIN_RATIO;
static float s_arrF;                        // ARR sebagai float, diisi controlApplyConfig()

static inline float clampf(float x, float lo, float hi)
{
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

// Dekimasi: ISR jalan tiap periode PWM (ADC di-trigger timer), tapi hitungan kontrol penuh (float, PI)
// hanya tiap s_div periode dengan ADC dirata-rata. Di periode lain ISR cuma memperbarui dithering duty.
static uint32_t s_div = 1;
static uint32_t s_accV = 0, s_accI = 0, s_accN = 0;
static float    s_target = 0.0f;            // duty dalam tick (float), sebelum dithering
static float    s_dErr   = 0.0f;            // sisa pecahan tick (noise shaping)
static bool     s_live   = false;           // closed-loop RUN dengan dithering: CCR diperbarui tiap periode
static bool     s_clamp  = false;           // LIN ditahan ON saat OFF (menahan Vout di 0 V)
static uint8_t  s_gap    = 0;               // jeda semua-LOW (langkah kontrol) sebelum start dari kondisi clamp
static volatile uint32_t s_isrMax = 0;      // siklus CPU terbanyak per panggilan ISR
static uint32_t s_cycPeriod = 420;          // siklus CPU per periode PWM

static inline void pwmStop()
{
  pwmOutputsOff();
  pwmApply(0);
  g_duty = 0;
  s_live  = false;
  s_clamp = false;
}

// Dithering orde-1: sisa pecahan tick dibawa ke periode berikutnya (rata-rata duty akurat,
// ±1 tick bergeser ke frekuensi tinggi, bukan limit cycle audio).
static inline void outputDither()
{
  const float u = s_target + s_dErr;
  float q = (float)(int32_t)(u + 0.5f);
  if (q < 0.0f) q = 0.0f;
  s_dErr = clampf(u - q, -1.0f, 1.0f);
  pwmApply((uint32_t)q);
}

static inline void controlStep(uint16_t rawVout, uint16_t rawVin)
{
  static float vramp = 0.0f, integ = 0.0f, dPrev = 0.0f;

  const float vout = (float)rawVout * (K_VOUT_BASE * g_cfg.calVout);
  const float vin  = (float)rawVin  * (K_VIN_BASE  * g_cfg.calVin);
  g_vout = vout;
  g_vin  = vin;

  // Proteksi software
  if (g_state != ST_FAULT) {
    uint8_t f = 0;
    if (vout > g_cfg.voutOvp) f |= FLT_OVP;
    if (vin  > g_cfg.vinOvp)  f |= FLT_VIN;
    if (f) { pwmStop(); g_fault = f; g_state = ST_FAULT; }
  }
  if (g_state == ST_FAULT) return;                // latched, di-clear lewat controlButtonPress()

  if (s_mode == MODE_TEST) {
    // Uji driver: gate digerakkan dari bench.cpp (loop). ISR hanya mengukur dan menjaga interlock Vin.
    if (s_clamp && !s_testRun) pwmStop();          // lepas penahan sisi bawah kalau masuk mode TEST
    if (s_testRun && vin > g_cfg.testVin) {
      s_testRun = false;
      pwmStop();
      g_fault = FLT_TESTVIN;
      g_state = ST_FAULT;
    }
    return;
  }

  bool startNow = false;
  if (g_state == ST_OFF) {
    if (!(s_enable && vin > g_cfg.vinMinOn)) {
      // Konverter OFF: tahan LIN ON selama Vout rendah, supaya kebocoran tidak menaikkan Vout.
      // Kalau Vout di atas ambang (kapasitor masih bermuatan), JANGAN dihubungkan ke GND lewat induktor:
      // arus puncak ~ Vout*sqrt(C/L). Hysteresis 0.5 V; kalau ada sumber luar di output, penahan dilepas.
      const float th = g_cfg.lsHold;
      if (th > 0.0f) {
        if (!s_clamp && vout < th)             { pwmLowSideHold(); pwmOutputsOn(); s_clamp = true; }
        else if (s_clamp && vout > th + 0.5f)  { pwmStop(); }
      } else if (s_clamp) {
        pwmStop();
      }
      return;
    }
    if (s_clamp) { pwmStop(); s_gap = 2; return; }  // lepas penahan: semua LOW dulu (HIN tidak boleh naik saat LIN masih ON)
    if (s_gap)   { s_gap--; return; }               // tunggu >= 2 periode semua-LOW
    vramp = vout;                                 // start dari Vout terukur (aman utk pre-bias)
    integ = 0.0f;
    s_dErr = 0.0f;
    dPrev = clampf(vout / vin, 0.0f, g_cfg.dutyMax);
    g_state = ST_RUN;
    startNow = true;
  } else if (!s_enable || vin < (g_cfg.vinMinOn - 1.0f)) {
    pwmStop();
    g_state = ST_OFF;
    return;
  }

  float d;
  if (s_mode == MODE_OPEN) {
    // Open-loop: duty = g_dset, dicapai dengan ramp OL_RAMP_PER_S. Start dari vout/vin (dPrev),
    // jadi output yang masih bermuatan tidak ditarik ke nol dengan tiba-tiba.
    d = olNextDuty(dPrev, clampf(g_dset, 0.0f, g_cfg.olDutyMax), g_cfg.olRamp * TS);
  } else {
    const float kp = g_cfg.kp;
    const float ki = g_cfg.ki;

    // Soft-start: ramp Vref menuju setpoint
    const float vset = g_vset;
    const float step = g_cfg.softstart * TS;
    if      (vramp < vset - step) vramp += step;
    else if (vramp > vset + step) vramp -= step;
    else                          vramp  = vset;

    // Feed-forward + PI
    const float err = vramp - vout;
    if (fabsf(err) > g_cfg.deadband) integ += ki * TS * err;   // deadband opsional (0 = mati)
    integ = clampf(integ, -g_cfg.integLim, g_cfg.integLim);

    d = clampf(vramp / vin + kp * err + integ, 0.0f, g_cfg.dutyMax);
    d = clampf(d, dPrev - g_cfg.dutySlew * (float)s_div, dPrev + g_cfg.dutySlew * (float)s_div);   // batasi laju perubahan duty
  }
  dPrev = d;

  // Closed-loop: dithering, CCR diperbarui tiap periode PWM (juga di langkah non-kontrol, lihat ISR).
  // Open-loop / dither mati: duty tetap, cukup ditulis sekali per langkah kontrol.
  s_target = d * s_arrF;
  if (s_mode == MODE_CLOSED && g_cfg.dither > 0.5f) {
    s_live = true;
    outputDither();
  } else {
    s_live = false;
    s_dErr = 0.0f;
    pwmApply((uint32_t)(s_target + 0.5f));
  }
  g_duty = d;

  if (startNow) pwmOutputsOn();
}

extern "C" void ADC_IRQHandler(void)
{
  if (ADC1->SR & ADC_SR_JEOC) {
    ADC1->SR = ~(ADC_SR_JEOC | ADC_SR_JSTRT);     // flag bersifat rc_w0
    const uint32_t t0 = DWT->CYCCNT;
    s_accV += ADC1->JDR1;
    s_accI += ADC1->JDR2;
    if (++s_accN >= s_div) {
      controlStep((uint16_t)(s_accV / s_accN), (uint16_t)(s_accI / s_accN));
      s_accV = s_accI = s_accN = 0;
    } else if (s_live) {
      outputDither();
    }
    const uint32_t c = DWT->CYCCNT - t0;
    if (c > s_isrMax) s_isrMax = c;
  }
}

bool controlApplyConfig()
{
  if (g_state == ST_RUN || s_testRun) return false;      // hanya saat OFF / FAULT dan uji tidak jalan

  NVIC_DisableIRQ(ADC_IRQn);                              // ISR tidak boleh jalan saat timer diubah
  pwmConfigure((uint32_t)(g_cfg.fswKHz * 1000.0f + 0.5f),
               (uint32_t)(g_cfg.deadTicks + 0.5f),
               (uint32_t)(g_cfg.adcTrig + 0.5f));
  s_div  = (uint32_t)(g_cfg.ctlDiv + 0.5f);
  if (s_div < 1) s_div = 1;
  s_accV = s_accI = s_accN = 0;
  s_live = false; s_clamp = false; s_gap = 0; s_dErr = 0.0f;   // pwmConfigure mematikan semua output
  s_arrF = (float)pwmPeriod();
  s_ts   = pwmPeriodSec() * (float)s_div;                     // langkah kontrol = s_div periode PWM
  s_cycPeriod = (uint32_t)((float)SystemCoreClock * pwmPeriodSec());
  if (ADC1->SR & ADC_SR_JEOC) ADC1->SR = ~(ADC_SR_JEOC | ADC_SR_JSTRT);   // buang konversi lama
  NVIC_ClearPendingIRQ(ADC_IRQn);
  NVIC_EnableIRQ(ADC_IRQn);
  return true;
}

void controlInit()
{
  s_arrF = (float)pwmPeriod();
  s_ts   = pwmPeriodSec();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // penghitung siklus CPU untuk ukur durasi ISR
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  __HAL_RCC_ADC1_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin  = GPIO_PIN_2 | GPIO_PIN_3;               // PA2 VIN, PA3 VOUT
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;   // ADCCLK = PCLK2/4 = 21 MHz

  ADC1->CR1   = ADC_CR1_SCAN | ADC_CR1_JEOCIE;
  ADC1->SMPR2 = (2UL << 6) | (2UL << 9);          // CH2, CH3: 28 siklus (impedansi sumber ~9k)
  // Urutan injected: JSQ3 = CH3 (VOUT) -> JDR1, JSQ4 = CH2 (VIN) -> JDR2
  ADC1->JSQR  = (1UL << 20) | (3UL << 10) | (2UL << 15);
  ADC1->CR2   = ADC_CR2_ADON
              | (5UL << ADC_CR2_JEXTSEL_Pos)      // 0101 = TIM3_CC4
              | (1UL << ADC_CR2_JEXTEN_Pos);      // rising edge
  delayMicroseconds(20);                          // stabilisasi ADC

  NVIC_SetPriority(ADC_IRQn, 0);                  // tertinggi: di atas I2C/EXTI/SysTick user
  NVIC_EnableIRQ(ADC_IRQn);
}

void controlSetVset(float v)
{
  g_vset = clampf(v, VSET_MIN, VSET_MAX);
}

void controlButtonPress()
{
  if (g_state == ST_FAULT) { g_fault = 0; s_enable = false; g_state = ST_OFF; }
  else                     { s_enable = !s_enable; }
}

void controlDisable()
{
  s_enable = false;
}

uint8_t controlMode()
{
  return s_mode;
}

void controlSetMode(uint8_t mode)
{
  if (g_state == ST_RUN || s_testRun) return;     // tidak boleh ganti mode saat jalan
  s_mode = (mode <= MODE_TEST) ? mode : (uint8_t)MODE_CLOSED;
  g_dset = 0.0f;
}

uint32_t controlIsrCycMax(bool reset)
{
  const uint32_t v = s_isrMax;
  if (reset) s_isrMax = 0;
  return v;
}

uint32_t controlPeriodCycles() { return s_cycPeriod; }
bool     controlLsHold()       { return s_clamp; }

bool controlTestArm()
{
  if (s_clamp) return false;                                    // tunggu penahan dilepas ISR (satu periode)
  if (s_mode != MODE_TEST || g_state != ST_OFF) return false;   // FAULT / RUN ditolak
  if (g_vin > g_cfg.testVin) return false;                       // Vin harus tidak tersambung
  s_enable = false;
  s_testRun = true;
  return true;
}

void controlTestDisarm()
{
  s_testRun = false;
}

bool controlTestRunning()
{
  return s_testRun;
}

void controlSetDuty(float d)
{
  g_dset = clampf(d, 0.0f, g_cfg.olDutyMax);
}