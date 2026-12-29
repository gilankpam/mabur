#include "mabur/crc16.h"

#include <algorithm>
#include <array>

#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define MABUR_CRC_NEON 1
#endif

namespace mabur {
namespace {
// CRC-16/CCITT-FALSE, poly 0x1021, MSB-first, slicing-by-N: kTable[0] is the
// classic one-lookup-per-byte table, built at compile time from the same
// bit-serial recurrence the reference (tests/test_crc16.cpp, devourer's
// Python) uses; kTable[k][b] is the CRC of byte b followed by k zero bytes.
// N bytes then cost N independent lookups instead of N chained ones (the
// chained load-to-use is what bounds the byte loop on the Cortex-A7).
// 8 slices (4 KB of tables) measured 5.1 ns/B on the SSC338Q against 10.2
// for the single table; 2 and 4 slices landed at 7.1 and 6.5.
constexpr int kN = 8;
using Tables = std::array<std::array<uint16_t, 256>, kN>;
constexpr Tables make_tables() {
  Tables t{};
  for (int i = 0; i < 256; ++i) {
    uint16_t crc = static_cast<uint16_t>(i << 8);
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    t[0][static_cast<size_t>(i)] = crc;
  }
  for (int k = 1; k < kN; ++k)
    for (size_t i = 0; i < 256; ++i) {
      const uint16_t p = t[static_cast<size_t>(k - 1)][i];
      t[static_cast<size_t>(k)][i] = static_cast<uint16_t>((p << 8) ^ t[0][p >> 8]);
    }
  return t;
}
constexpr Tables kTable = make_tables();

#ifdef MABUR_CRC_NEON
// The same CRC as a weighted sum: crc = sum of b[i] * x^(8*d + 16) mod P,
// d = the byte's distance from the end. A weight is 16 bits, so one byte
// costs two carry-less 8x8 multiplies, and vmull_p8 does eight bytes at a
// time; the products XOR up unreduced in 16-bit lanes and reduce once at
// the end. Measured 335 MB/s on the Cortex-A7 against 205 for the slicing
// loop (1382-byte packets). Entry kW-1-d holds the weight of distance d, so a buffer of any
// length reads the tables forwards from kW-len.
constexpr size_t kW = 2048;
struct Weights {
  std::array<uint8_t, kW> lo, hi;
};
constexpr Weights make_weights() {
  Weights w{};
  uint16_t x = 0x1021;  // x^16 mod P
  for (size_t d = 0; d < kW; ++d) {
    w.lo[kW - 1 - d] = static_cast<uint8_t>(x);
    w.hi[kW - 1 - d] = static_cast<uint8_t>(x >> 8);
    x = static_cast<uint16_t>((x << 8) ^ kTable[0][x >> 8]);
  }
  return w;
}
constexpr Weights kWeights = make_weights();

// len is a multiple of 16, 16 <= len <= kW.
uint16_t crc16_weighted(const uint8_t* p, size_t len, uint16_t crc) {
  const uint8_t* wl = kWeights.lo.data() + (kW - len);
  const uint8_t* wh = kWeights.hi.data() + (kW - len);
  // The running CRC is the same as XORing it into the first two bytes.
  const uint8_t iv[16] = {static_cast<uint8_t>(crc >> 8), static_cast<uint8_t>(crc)};
  uint8x16_t fix = vld1q_u8(iv);
  uint16x8_t al = vdupq_n_u16(0), ah = al, bl = al, bh = al;
#define MABUR_PM(s, w) \
  vreinterpretq_u16_p16(vmull_p8(vreinterpret_p8_u8(s), vreinterpret_p8_u8(w)))
  for (size_t i = 0; i < len; i += 16) {
    const uint8x16_t s = veorq_u8(vld1q_u8(p + i), fix);
    fix = vdupq_n_u8(0);
    const uint8x16_t l = vld1q_u8(wl + i), h = vld1q_u8(wh + i);
    al = veorq_u16(al, MABUR_PM(vget_low_u8(s), vget_low_u8(l)));
    bl = veorq_u16(bl, MABUR_PM(vget_high_u8(s), vget_high_u8(l)));
    ah = veorq_u16(ah, MABUR_PM(vget_low_u8(s), vget_low_u8(h)));
    bh = veorq_u16(bh, MABUR_PM(vget_high_u8(s), vget_high_u8(h)));
  }
#undef MABUR_PM
  uint16_t l8[8], h8[8];
  vst1q_u16(l8, veorq_u16(al, bl));
  vst1q_u16(h8, veorq_u16(ah, bh));
  uint32_t lo = 0, hi = 0;
  for (int k = 0; k < 8; ++k) {
    lo ^= l8[k];
    hi ^= h8[k];
  }
  const uint32_t v = lo ^ (hi << 8);  // up to 23 bits; kTable[0][t] is t * x^16 mod P
  return static_cast<uint16_t>(v ^ kTable[0][v >> 16]);
}
#endif
}  // namespace

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t init) {
  uint16_t crc = init;
  size_t i = 0;
#ifdef MABUR_CRC_NEON
  // The vector path takes the buffer's tail; a short buffer gains nothing.
  const size_t vec = len >= 64 ? std::min(len & ~static_cast<size_t>(15), kW) : 0;
  const size_t tail_at = len - vec;
  len = tail_at;
#endif
  for (; i + kN <= len; i += kN) {
    // The state folds into the first two bytes; byte j has kN-1-j bytes after it.
    uint16_t x = kTable[kN - 1][(crc >> 8) ^ data[i]] ^
                 kTable[kN - 2][(crc & 0xFF) ^ data[i + 1]];
    for (int j = 2; j < kN; ++j) x ^= kTable[kN - 1 - j][data[i + j]];
    crc = x;
  }
  for (; i < len; ++i)
    crc = static_cast<uint16_t>((crc << 8) ^ kTable[0][((crc >> 8) ^ data[i]) & 0xFF]);
#ifdef MABUR_CRC_NEON
  if (vec) crc = crc16_weighted(data + tail_at, vec, crc);
#endif
  return crc;
}

}  // namespace mabur
