/*
 * settings.cpp - parameter yang bisa disimpan di EEPROM.
 *
 * Format di EEPROM (alamat EEPROM_BASE_ADDR), versi 2:
 *   magic(4) | versi(2) | panjang(2) | Settings(88) | CRC16(2)
 * Versi lama (v1: 24 byte, v2: 80 byte) masih dibaca: field yang ada dipakai, sisanya default config.h.
 * Kalau magic/versi/panjang/CRC tidak cocok -> pakai default dari config.h.
 * Semua nilai di-clamp setelah dibaca (CRC benar tidak menjamin nilainya masuk akal).
 */
#include "settings.h"
#include "config.h"
#include "eeprom.h"
#include "control.h"
#include <string.h>
#include <stddef.h>

static Settings makeDefaults()
{
  Settings s;
  s.vset      = VSET_DEFAULT;
  s.kp        = KP;
  s.ki        = KI;
  s.softstart = SOFTSTART_VPS;
  s.calVout   = 1.0f;
  s.calVin    = 1.0f;
  s.fswKHz    = (float)FSW_HZ / 1000.0f;
  s.deadTicks = (float)DEADTIME_TICKS;
  s.adcTrig   = (float)ADC_TRIG_TICKS;
  s.dutyMax   = DUTY_MAX;
  s.dutySlew  = DUTY_SLEW;
  s.integLim  = INTEG_LIMIT;
  s.dither    = (float)DUTY_DITHER;
  s.deadband  = INTEG_DEADBAND_V;
  s.olDutyMax = OL_DUTY_MAX;
  s.olRamp    = OL_RAMP_PER_S;
  s.voutOvp   = VOUT_OVP;
  s.vinOvp    = VIN_OVP;
  s.vinMinOn  = VIN_MIN_ON;
  s.testVin   = TEST_VIN_MAX;
  s.ctlDiv    = (float)CTRL_DIV;
  s.lsHold    = LS_HOLD_V;
  return s;
}

Settings g_cfg = makeDefaults();
static SettingsStatus s_status = CFG_DEFAULT;

/*
 * Batas fsw 200 kHz: dua kanal ADC (~3.8 us) + ISR harus selesai dalam satu periode.
 * Batas dead-time bawah 8 tick (~95 ns): penjaga supaya tidak tak sengaja 0 -> shoot-through.
 * Dead-time yang aman untuk MOSFET+RG kamu dihitung terpisah (lihat saran ~125 ns minimum), jangan pakai batas ini sebagai acuan.
 */
const SettingLimits kSettingList[] = {
  { &Settings::vset,      "Vset",    VSET_MIN, VSET_MAX, 0.1f,    2 },
  { &Settings::kp,        "Kp",      0.0f,     0.05f,    0.0005f, 4 },
  { &Settings::ki,        "Ki",      0.0f,     500.0f,   5.0f,    1 },
  { &Settings::softstart, "SoftSt",  5.0f,     500.0f,   5.0f,    0 },
  { &Settings::calVout,   "CalVo",   0.90f,    1.10f,    0.001f,  3 },
  { &Settings::calVin,    "CalVi",   0.90f,    1.10f,    0.001f,  3 },
  { &Settings::fswKHz,    "Fsw kHz", 50.0f,    200.0f,   5.0f,    0 },
  { &Settings::deadTicks, "DeadT",   8.0f,     60.0f,    1.0f,    0 },
  { &Settings::adcTrig,   "AdcTrg",  1.0f,     60.0f,    1.0f,    0 },
  { &Settings::dutyMax,   "DutyMx",  0.30f,    0.95f,    0.01f,   2 },
  { &Settings::dutySlew,  "Slew",    0.001f,   0.05f,    0.001f,  3 },
  { &Settings::integLim,  "IntLim",  0.02f,    0.50f,    0.01f,   2 },
  { &Settings::dither,    "Dither",  0.0f,     1.0f,     1.0f,    0 },
  { &Settings::deadband,  "DBand V", 0.0f,     0.20f,    0.005f,  3 },
  { &Settings::olDutyMax, "OL max",  0.05f,    0.90f,    0.05f,   2 },
  { &Settings::olRamp,    "OL ramp", 0.05f,    2.0f,     0.05f,   2 },
  { &Settings::voutOvp,   "VoOVP",   5.0f,     18.0f,    0.5f,    1 },
  { &Settings::vinOvp,    "ViOVP",   10.0f,    35.0f,    1.0f,    0 },
  { &Settings::vinMinOn,  "ViMinOn", 0.0f,     30.0f,    0.5f,    1 },
  { &Settings::testVin,   "TstVin",  0.0f,     40.0f,    1.0f,    0 },
  { &Settings::ctlDiv,    "CtlDiv",  1.0f,     8.0f,     1.0f,    0 },
  { &Settings::lsHold,    "LsHold V",0.0f,     5.0f,     0.1f,    1 },
};
const uint8_t kSettingCount = (uint8_t)(sizeof(kSettingList) / sizeof(kSettingList[0]));

static_assert(sizeof(Settings) == 88, "Settings harus 22 float tanpa padding");

struct Blob {
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  Settings s;
  uint16_t crc;
};
static const uint32_t BLOB_MAGIC   = 0x314B5542UL;   // 'BUK1'
static const uint16_t BLOB_VERSION = 3;
static const uint16_t kLenOfVersion[BLOB_VERSION + 1] = { 0, 24, 80, 88 };   // panjang Settings per versi

static uint16_t crc16(const uint8_t* p, size_t n)
{
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)((uint16_t)(*p++) << 8);
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

static bool finiteF(float x) { return (x == x) && (x - x == 0.0f); }

void settingsDefaults(Settings& s)
{
  s = makeDefaults();
}

void settingsClamp(Settings& s)
{
  const Settings d = makeDefaults();
  for (uint8_t i = 0; i < kSettingCount; i++) {
    const SettingLimits& it = kSettingList[i];
    float v = s.*(it.field);
    if (!finiteF(v)) v = d.*(it.field);       // NaN / Inf -> default
    if (v < it.minv) v = it.minv;
    if (v > it.maxv) v = it.maxv;
    s.*(it.field) = v;
  }
  // Nilai bilangan bulat dan saklar
  s.fswKHz    = (float)(int32_t)(s.fswKHz    + 0.5f);
  s.deadTicks = (float)(int32_t)(s.deadTicks + 0.5f);
  s.adcTrig   = (float)(int32_t)(s.adcTrig   + 0.5f);
  s.ctlDiv    = (float)(int32_t)(s.ctlDiv    + 0.5f);
  s.dither    = (s.dither >= 0.5f) ? 1.0f : 0.0f;
}

SettingsStatus settingsStatus() { return s_status; }

// Baca blob EEPROM (versi 1..3). Field yang tidak ada di versi lama diisi default config.h.
static bool loadFromEeprom(Settings& out)
{
  uint8_t buf[8 + sizeof(Settings) + 2];
  if (!eepromRead(EEPROM_BASE_ADDR, buf, 8)) return false;
  uint32_t magic; uint16_t ver, len;
  memcpy(&magic, buf, 4);
  memcpy(&ver,   buf + 4, 2);
  memcpy(&len,   buf + 6, 2);
  if (magic != BLOB_MAGIC) return false;
  if (ver < 1 || ver > BLOB_VERSION || len != kLenOfVersion[ver]) return false;

  if (!eepromRead(EEPROM_BASE_ADDR, buf, (size_t)(8 + len + 2))) return false;
  uint16_t crcStored;
  memcpy(&crcStored, buf + 8 + len, 2);
  if (crcStored != crc16(buf, (size_t)(8 + len))) return false;

  out = makeDefaults();
  memcpy(&out, buf + 8, len);                 // field lama menempati awal struct
  return true;
}

void settingsInit()
{
  eepromInit();
  if (!eepromPresent()) { s_status = CFG_NO_EEPROM; g_vset = g_cfg.vset; return; }

  Settings s;
  if (loadFromEeprom(s)) {
    settingsClamp(s);
    g_cfg = s;
    s_status = CFG_LOADED;
  } else {
    s_status = CFG_DEFAULT;                   // kosong / rusak: tetap default dari config.h
  }
  g_vset = g_cfg.vset;
}

bool settingsSave(const Settings& in)
{
  Settings s = in;
  settingsClamp(s);

  Blob b;
  memset(&b, 0, sizeof b);
  b.magic   = BLOB_MAGIC;
  b.version = BLOB_VERSION;
  b.length  = sizeof(Settings);
  b.s       = s;
  b.crc     = crc16((const uint8_t*)&b, offsetof(Blob, crc));

  if (!eepromWrite(EEPROM_BASE_ADDR, (const uint8_t*)&b, sizeof b)) return false;

  Blob r;
  memset(&r, 0, sizeof r);
  if (!eepromRead(EEPROM_BASE_ADDR, (uint8_t*)&r, sizeof r)) return false;
  if (memcmp(&b, &r, sizeof b) != 0) return false;         // verifikasi baca ulang

  g_cfg = s;
  s_status = CFG_LOADED;
  return true;
}