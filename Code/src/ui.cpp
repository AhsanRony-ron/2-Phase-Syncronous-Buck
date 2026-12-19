/*
 * ui.cpp - encoder, tombol (pendek / tahan), halaman utama, menu EEPROM, halaman uji driver, OLED, monitor USB.
 *
 * Tombol (ENC_SW), aksi dipicu saat dilepas (pendek) atau saat mencapai MENU_HOLD_MS (tahan):
 *   Halaman utama : pendek = start/stop (atau clear fault) ; tahan 1 dtk = masuk menu EEPROM
 *                   (menu hanya bisa dimasuki saat konverter / uji tidak jalan)
 *                   encoder = ubah Vset (closed-loop) atau duty (open-loop, hanya saat RUN)
 *                   mode TEST: encoder = pilih uji, pendek = mulai/berhenti uji (lihat bench.h)
 *   Menu          : putar = pilih item ; pendek = edit / selesai edit ;
 *                   tahan 1 dtk = SIMPAN ke EEPROM lalu kembali ke halaman utama
 *                   item "Mode" = ganti CLOSED -> OPEN -> TEST (langsung berlaku, tidak disimpan;
 *                   setelah reset selalu closed-loop)
 *                   item "Reset default" = isi nilai default (belum tersimpan sebelum ditahan)
 *                   item "Batal tanpa simpan" = keluar tanpa menyimpan
 * Saat di menu, konverter dikunci OFF (tidak bisa start).
 */
#include "ui.h"
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <string.h>
#include "config.h"
#include "control.h"
#include "settings.h"
#include "bench.h"
#include "pwm.h"

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

/* ---------------- Pesan sementara (baris bawah / judul menu) ---------------- */
static char     s_msg[22];
static uint32_t s_msgUntil = 0;

static void showMsg(const char* m, uint32_t ms)
{
  strncpy(s_msg, m, sizeof s_msg - 1);
  s_msg[sizeof s_msg - 1] = 0;
  s_msgUntil = millis() + ms;
}

static bool msgActive() { return (int32_t)(s_msgUntil - millis()) > 0; }
static void clearMsg()  { s_msgUntil = millis(); }

/* ---------------- Encoder ---------------- */
static volatile int32_t encCount = 0;

static void encISR()
{
  static uint8_t st = 0;
  static const int8_t tbl[16] = { 0,-1, 1, 0,  1, 0, 0,-1, -1, 0, 0, 1,  0, 1,-1, 0 };
  st = (uint8_t)(((st << 2) | (digitalRead(ENC_B) << 1) | digitalRead(ENC_A)) & 0x0F);
  encCount += tbl[st];
}

// Jumlah detent sejak panggilan terakhir (arah terbalik? tukar ENC_A <-> ENC_B).
static int32_t encoderDelta()
{
  static int32_t last = 0;
  const int32_t d = (encCount - last) / ENC_STEPS_PER_DETENT;
  last += d * ENC_STEPS_PER_DETENT;
  return d;
}

/* ---------------- Tombol: pendek / tahan ---------------- */
enum BtnEvent : uint8_t { BTN_NONE = 0, BTN_SHORT = 1, BTN_LONG = 2 };

static BtnEvent buttonPoll()
{
  static bool     raw = true, stable = true;      // HIGH = lepas (pull-up)
  static bool     longDone = false;
  static uint32_t tChange = 0, tPress = 0;
  const uint32_t  now = millis();

  const bool r = digitalRead(ENC_SW);
  if (r != raw) { raw = r; tChange = now; }

  if (raw != stable && (now - tChange) >= 30) {   // debounce 30 ms
    stable = raw;
    if (!stable) { tPress = now; longDone = false; }
    else if (!longDone) return BTN_SHORT;         // dilepas sebelum 1 detik
  }
  if (!stable && !longDone && (now - tPress) >= MENU_HOLD_MS) {
    longDone = true;                              // pelepasan setelah ini tidak jadi event
    return BTN_LONG;
  }
  return BTN_NONE;
}

/* ---------------- Mode UI ---------------- */
enum UiMode : uint8_t { UI_HOME = 0, UI_MENU = 1 };
static UiMode   s_mode = UI_HOME;
static Settings s_ed;                             // salinan yang diedit (g_cfg tidak berubah sebelum simpan)
static uint8_t  s_cursor = 0;
static bool     s_editing = false;

static const uint8_t ITEM_MODE    = 0;            // offset dari kSettingCount
static const uint8_t ITEM_DEFAULT = 1;
static const uint8_t ITEM_CANCEL  = 2;

static uint8_t menuItemCount() { return (uint8_t)(kSettingCount + 3); }

// Konverter jalan, atau uji driver sedang menggerakkan gate.
static bool converterBusy() { return g_state == ST_RUN || benchRunning(); }

static void menuEnter()
{
  controlDisable();                               // konverter tidak boleh start selama menu
  s_ed = g_cfg;
  s_ed.vset = g_vset;                             // vset yang sedang dipakai ikut tersimpan
  s_cursor = 0;
  s_editing = false;
  s_mode = UI_MENU;
}

static void menuSave()
{
  if (settingsSave(s_ed)) {
    controlSetVset(g_cfg.vset);
    controlApplyConfig();                         // fsw / dead-time / trigger ADC baru berlaku sekarang
    s_mode = UI_HOME;
    s_editing = false;
    showMsg("TERSIMPAN", 1500);
  } else {
    showMsg("EEPROM GAGAL", 1500);                // tetap di menu supaya editan tidak hilang
  }
}

static void homeTask(BtnEvent ev, int32_t d)
{
  const uint8_t mode = controlMode();

  if (mode == MODE_TEST) {
    // Uji driver: encoder memilih uji (saat berhenti), klik pendek = mulai / berhenti.
    if (d && !benchRunning()) benchSelect((int32_t)benchSelected() + d);
    if (ev == BTN_SHORT) {
      if (g_state == ST_FAULT)  controlButtonPress();           // clear fault
      else if (benchRunning())  benchStop();
      else if (benchStart())    clearMsg();                     // hapus pesan lama (mis. "LEPAS VIN!")
      else                      showMsg("LEPAS VIN!", 1500);    // Vin harus tidak tersambung
    } else if (ev == BTN_LONG) {
      if (converterBusy()) showMsg("STOP DULU", 1200);
      else                 menuEnter();
    }
    return;
  }

  if (mode == MODE_OPEN) {
    // Open-loop: encoder mengatur duty. Selama tidak RUN duty diminta selalu 0,
    // jadi setiap start dimulai dari 0 dan dinaikkan pelan-pelan dari encoder.
    if (g_state == ST_RUN) { if (d) controlSetDuty(g_dset + (float)d * OL_DUTY_STEP); }
    else                   controlSetDuty(0.0f);
  } else if (d) {
    controlSetVset(g_vset + (float)d * VSET_STEP);
  }

  if (ev == BTN_SHORT) {
    controlButtonPress();
  } else if (ev == BTN_LONG) {
    if (converterBusy()) showMsg("STOP DULU", 1200);
    else                 menuEnter();
  }
}

static void menuTask(BtnEvent ev, int32_t d)
{
  if (converterBusy()) { s_mode = UI_HOME; s_editing = false; return; }   // pengaman

  if (ev == BTN_LONG) { menuSave(); return; }

  if (s_editing) {
    if (d) {
      const SettingLimits& it = kSettingList[s_cursor];
      float v = s_ed.*(it.field) + (float)d * it.step;
      if (v < it.minv) v = it.minv;
      if (v > it.maxv) v = it.maxv;
      s_ed.*(it.field) = v;
    }
    if (ev == BTN_SHORT) s_editing = false;
  } else {
    if (d) {
      int32_t c = (int32_t)s_cursor + d;
      if (c < 0) c = 0;
      if (c > (int32_t)menuItemCount() - 1) c = (int32_t)menuItemCount() - 1;
      s_cursor = (uint8_t)c;
    }
    if (ev == BTN_SHORT) {
      if (s_cursor < kSettingCount) {
        s_editing = true;
      } else if (s_cursor == kSettingCount + ITEM_MODE) {
        controlSetMode((uint8_t)((controlMode() + 1) % 3));     // langsung berlaku, tidak disimpan
        switch (controlMode()) {
          case MODE_OPEN: showMsg("MODE: OPEN LOOP", 1500);   break;
          case MODE_TEST: showMsg("MODE: TEST DRIVER", 1500); break;
          default:        showMsg("MODE: CLOSED LOOP", 1500); break;
        }
      } else if (s_cursor == kSettingCount + ITEM_DEFAULT) {
        settingsDefaults(s_ed);
        showMsg("DEFAULT DIMUAT", 1200);
      } else {
        s_mode = UI_HOME;                          // batal tanpa simpan
      }
    }
  }
}

/* ---------------- Display ---------------- */
static void drawHome()
{
  const float vs = g_vset, vo = g_vout, vi = g_vin, d = g_duty * 100.0f;
  const float ds = g_dset * 100.0f;
  const uint8_t st = g_state, fl = g_fault;

  u8g2.setCursor(0, 10);
  if (controlMode() == MODE_OPEN) { u8g2.print("OL DSET "); u8g2.print(ds, 1); u8g2.print(" %"); }
  else                            { u8g2.print("SET  ");     u8g2.print(vs, 2); u8g2.print(" V"); }
  u8g2.setCursor(0, 22); u8g2.print("VOUT "); u8g2.print(vo, 2); u8g2.print(" V");
  u8g2.setCursor(0, 34); u8g2.print("VIN  "); u8g2.print(vi, 2); u8g2.print(" V");
  u8g2.setCursor(0, 46); u8g2.print("DUTY "); u8g2.print(d, 1); u8g2.print(" %");
  u8g2.setCursor(0, 58);
  if (st == ST_FAULT) {                            // fault selalu menimpa pesan sementara
    u8g2.print("FAULT ");
    if (fl & FLT_OVP) u8g2.print("OVP ");
    if (fl & FLT_VIN) u8g2.print("VIN ");
  }
  else if (msgActive())    u8g2.print(s_msg);
  else if (st == ST_RUN)   u8g2.print("RUN");
  else                     u8g2.print("OFF (klik = start)");
}

static void drawTest()
{
  const uint8_t id = benchSelected();
  const float vi = g_vin;
  const uint8_t st = g_state, fl = g_fault;

  u8g2.setCursor(0, 10);
  u8g2.print("T"); u8g2.print(id + 1); u8g2.print(" "); u8g2.print(benchName(id));

  u8g2.setCursor(0, 22);
  u8g2.print("VIN "); u8g2.print(vi, 1); u8g2.print(" V");
  if (vi > g_cfg.testVin) u8g2.print(" LEPAS!");

  u8g2.setCursor(0, 34); u8g2.print(benchHint1(id));
  u8g2.setCursor(0, 46);
  const char* h2 = benchHint2(id);
  if (h2) u8g2.print(h2);
  else  { u8g2.print("harus ~"); u8g2.print(benchExpectedSum(), 3); }

  u8g2.setCursor(0, 58);
  if (st == ST_FAULT) {                            // fault selalu menimpa pesan sementara
    u8g2.print("FAULT ");
    if (fl & FLT_TESTVIN) u8g2.print("VIN ADA ");
    if (fl & FLT_OVP)     u8g2.print("OVP ");
  }
  else if (msgActive())         u8g2.print(s_msg);
  else if (benchRunning())      u8g2.print("JALAN (klik=stop)");
  else                          u8g2.print("STOP (klik=mulai)");
}

static void drawMenu()
{
  static uint8_t first = 0;
  const uint8_t n = menuItemCount();

  if (s_cursor < first)      first = s_cursor;
  if (s_cursor > first + 3)  first = (uint8_t)(s_cursor - 3);

  u8g2.setCursor(0, 10);
  if (msgActive())      u8g2.print(s_msg);
  else if (s_editing) {
    const SettingLimits& it = kSettingList[s_cursor];
    const float v = s_ed.*(it.field);
    if (it.field == &Settings::fswKHz)         { u8g2.print("aktual "); u8g2.print(pwmActualKHz(v), 1); u8g2.print(" kHz"); }
    else if (it.field == &Settings::deadTicks) { u8g2.print("= ");      u8g2.print((int)(v * pwmTickNs() + 0.5f)); u8g2.print(" ns"); }
    else                                       u8g2.print("EDIT  putar+klik");
  }
  else                  u8g2.print("MENU  tahan=SIMPAN");
  u8g2.drawHLine(0, 13, 128);

  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t idx = (uint8_t)(first + i);
    if (idx >= n) break;
    const int y = 25 + 12 * i;

    u8g2.setCursor(0, y);
    if (idx == s_cursor) u8g2.print(s_editing ? "*" : ">");

    u8g2.setCursor(8, y);
    if (idx < kSettingCount) {
      const SettingLimits& it = kSettingList[idx];
      u8g2.print(it.name);
      u8g2.setCursor(72, y);
      u8g2.print(s_ed.*(it.field), it.decimals);
    } else if (idx == kSettingCount + ITEM_MODE) {
      const uint8_t m = controlMode();
      u8g2.print("Mode");
      u8g2.setCursor(72, y);
      u8g2.print(m == MODE_OPEN ? "OPEN" : (m == MODE_TEST ? "TEST" : "CLOSED"));
    } else if (idx == kSettingCount + ITEM_DEFAULT) {
      u8g2.print("Reset default");
    } else {
      u8g2.print("Batal tanpa simpan");
    }
  }
}

// Pengiriman ke OLED dipecah per halaman (8 baris x 128 byte, ~3 ms masing-masing), satu halaman per
// iterasi loop(). sendBuffer() sekaligus memblokir ~25 ms sehingga tombol yang ditekan singkat bisa terlewat.
static uint8_t s_sendRow = 8;                     // 8 = tidak ada pengiriman yang sedang berjalan

static void displayTask()
{
  static uint32_t t = 0;
  if (s_sendRow < 8) {                            // lanjutkan pengiriman frame sebelumnya
    u8g2.updateDisplayArea(0, s_sendRow, 16, 1);
    s_sendRow++;
    return;
  }
  const uint32_t period = (s_mode == UI_MENU) ? 100 : 150;
  if (millis() - t < period) return;
  t = millis();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tr);
  if (s_mode == UI_MENU)                    drawMenu();
  else if (controlMode() == MODE_TEST)      drawTest();
  else                                      drawHome();
  s_sendRow = 0;                                  // kirim per halaman mulai iterasi berikutnya
}

/* ---------------- Monitor USB sederhana ---------------- */
static void monitorTask()
{
  static uint32_t t = 0;
  if (millis() - t < 500) return;
  if (!Serial) return;
  t = millis();
  const uint8_t m = controlMode();
  Serial.print("SET "); Serial.print(g_vset, 2);
  Serial.print(" VOUT "); Serial.print(g_vout, 2);
  Serial.print(" VIN ");  Serial.print(g_vin, 1);
  Serial.print(" D ");    Serial.print(g_duty * 100.0f, 1);
  Serial.print(" M ");    Serial.print(m == MODE_OPEN ? "OL" : (m == MODE_TEST ? "TS" : "CL"));
  Serial.print(" ST ");   Serial.print(g_state);
  Serial.print(" LS ");   Serial.print(controlLsHold() ? 1 : 0);
  Serial.print(" ISR ");  Serial.print((int)controlIsrCycMax(true));    // siklus CPU terbanyak per ISR sejak cetak terakhir
  Serial.print("/");      Serial.println((int)controlPeriodCycles());   // siklus CPU per periode PWM
}

/* ---------------- Publik ---------------- */
void uiInit()
{
  pinMode(ENC_A,  INPUT_PULLUP);
  pinMode(ENC_B,  INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encISR, CHANGE);

  Wire.setSDA(OLED_SDA);
  Wire.setSCL(OLED_SCL);
  u8g2.setBusClock(400000);
  u8g2.begin();

  Serial.begin(115200);                // USB CDC: baud diabaikan; JANGAN pakai while(!Serial)
  NVIC_SetPriority(OTG_FS_IRQn, 5);    // setelah begin(); lebih rendah dari ADC ISR (0)
}

void uiShowBootStatus()
{
  switch (settingsStatus()) {
    case CFG_LOADED:    showMsg("EEPROM OK", 1500); break;
    case CFG_DEFAULT:   showMsg("EEPROM KOSONG:DEFAULT", 2000); break;
    default:            showMsg("EEPROM TIDAK ADA", 2000); break;
  }
}

void uiTask()
{
  benchTask();                         // pengisian ulang bootstrap (uji HIN) harus sering dipanggil

  const BtnEvent ev = buttonPoll();
  const int32_t  d  = encoderDelta();

  if (s_mode == UI_HOME) homeTask(ev, d);
  else                   menuTask(ev, d);

  displayTask();
  monitorTask();
}