// Decoding of the EasyStart Pro's settings frames (listen only, nothing is sent).
// Layout taken from the Hydronic S3 notes (farnham26) and checked on an Airtronic D2 24 V
// with an EasyStart Pro on 2026-12-13 (settings changed on the Pro, frames read on the bus).
//
// Timer 1/2/3 = 0x67 / 0x68 / 0x69:
//   B0 setpoint in 0.1 degC (BE = 19.0, 50 = 8.0)   [values above 25.5 degC: not seen yet]
//   B1 weekdays, bit 1 = Monday ... bit 7 = Sunday
//   B2 bits 0-4 hour     B3 bits 0-5 minute
//   B4 mode: 01 heat, 02 fan, 03 residual heat
//   B5 bit 7 = active, bits 0-6 = duration in minutes
//   B6 change counter (1 -> 2 -> 3 -> 1, 0 after power-up)
// Clock = 0x10A:
//   B0 bits 0-2 weekday (Monday = 0), B1 bits 2-7 minute, B1 bit 0 / bit 1 = weekday set / time set,
//   B2 bits 0-5 second, bits 6-7 change counter, B3 bits 0-4 hour
#pragma once
#include <string>
#include <cstdio>
#include <cstdint>

inline uint64_t pro_pack(const uint8_t *d, uint8_t n) {
  uint64_t v = 0;
  for (uint8_t i = 0; i < n && i < 8; i++) v |= (uint64_t) d[i] << (8 * i);
  return v;
}

inline bool pro_timer_active(uint64_t raw) { return ((raw >> 40) & 0x80) != 0; }

inline std::string pro_timer_text(uint64_t raw) {
  uint8_t d[7];
  for (uint8_t i = 0; i < 7; i++) d[i] = (raw >> (8 * i)) & 0xFF;
  static const char *const DAYS[7] = {"lun", "mar", "mer", "jeu", "ven", "sam", "dim"};
  const uint8_t mask = d[1] & 0xFE;
  std::string days;
  if (mask == 0xFE) days = "Tous les jours";
  else if (mask == 0x3E) days = "Lun-ven";
  else if (mask == 0xC0) days = "Sam-dim";
  else if (mask == 0x00) days = "Aucun jour";
  else {
    for (uint8_t i = 0; i < 7; i++)
      if (mask & (1 << (i + 1))) { if (!days.empty()) days += " "; days += DAYS[i]; }
  }
  char mode[32];
  switch (d[4]) {
    case 0x01: snprintf(mode, sizeof(mode), "chauffe %.0f °C", d[0] / 10.0f); break;
    case 0x02: snprintf(mode, sizeof(mode), "ventilation"); break;
    case 0x03: snprintf(mode, sizeof(mode), "chaleur résiduelle"); break;
    default:   snprintf(mode, sizeof(mode), "mode %02X", d[4]); break;
  }
  char out[96];
  snprintf(out, sizeof(out), "%s %02u:%02u, %s, %u min, %s", days.c_str(), (unsigned) (d[2] & 0x1F),
           (unsigned) (d[3] & 0x3F), mode, (unsigned) (d[5] & 0x7F), (d[5] & 0x80) ? "ACTIVE" : "inactive");
  return out;
}

inline std::string pro_clock_text(uint64_t raw) {
  uint8_t d[6];
  for (uint8_t i = 0; i < 6; i++) d[i] = (raw >> (8 * i)) & 0xFF;
  static const char *const DAYS[8] = {"lun", "mar", "mer", "jeu", "ven", "sam", "dim", "?"};
  const bool set = (d[1] & 0x02) != 0;
  char out[80];
  if (set)
    snprintf(out, sizeof(out), "Réglée (%s %02u:%02u au dernier réglage)", DAYS[d[0] & 0x07], (unsigned) (d[3] & 0x1F),
             (unsigned) (d[1] >> 2));
  else
    snprintf(out, sizeof(out), "Non réglée (repartie de lundi 00:00)");
  return out;
}
