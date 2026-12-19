#pragma once
// Fungsi murni untuk kontrol (tanpa akses hardware, bisa diuji di host).

// Satu langkah ramp duty menuju target dengan langkah maksimum `step` per panggilan.
static inline float olNextDuty(float d, float target, float step)
{
  if (d < target - step) return d + step;
  if (d > target + step) return d - step;
  return target;
}
