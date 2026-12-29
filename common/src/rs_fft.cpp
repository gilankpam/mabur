#include "mabur/rs_fft.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <mutex>
#include <vector>

#include "mabur/gf256.h"

#if defined(__aarch64__) || defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define MABUR_RS_NEON 1
#else
#define MABUR_RS_NEON 0
#endif

namespace mabur::rs {
namespace {

struct Tables {
  // skew[j][i]: the subspace polynomial of span{1, 2, .., 2^(j-1)}, scaled to
  // be 1 at point 2^j, at point i. It is constant on a block of 2^j points
  // and differs by 1 between the two halves of a block of 2^(j+1), which is
  // what makes one layer of the transform a butterfly.
  uint8_t skew[8][256];
  // c * s = lo[c][s & 15] ^ hi[c][s >> 4]
  alignas(16) uint8_t lo[256][16];
  alignas(16) uint8_t hi[256][16];
  Tables() {
    for (int j = 0; j < 8; ++j) {
      auto s = [&](int x) {
        uint8_t p = 1;
        for (int u = 0; u < (1 << j); ++u) p = gf::mul(p, static_cast<uint8_t>(x ^ u));
        return p;
      };
      const uint8_t n = gf::inv(s(1 << j));
      for (int i = 0; i < 256; ++i) skew[j][i] = gf::mul(s(i), n);
    }
    for (int c = 0; c < 256; ++c)
      for (int x = 0; x < 16; ++x) {
        lo[c][x] = gf::mul(static_cast<uint8_t>(c), static_cast<uint8_t>(x));
        hi[c][x] = gf::mul(static_cast<uint8_t>(c), static_cast<uint8_t>(x << 4));
      }
  }
};
const Tables& tables() {
  static const Tables t;
  return t;
}

int pow2ceil(int r) {
  int m = 1;
  while (m < r) m <<= 1;
  return m;
}

#define MABUR_RS_INLINE static inline __attribute__((always_inline))

#if MABUR_RS_NEON
// The nibble-table multiply. A butterfly stores its result, so the product
// has to be reduced at once; the carry-less multiply that wins for a
// weighted sum (its reduction waits for the whole sum) is 1.4x slower here
// on the Cortex-A7.
MABUR_RS_INLINE uint8x16_t mul16(uint8x16_t s, uint8x16_t tlo, uint8x16_t thi, uint8x16_t mask) {
#if defined(__aarch64__)
  return veorq_u8(vqtbl1q_u8(tlo, vandq_u8(s, mask)), vqtbl1q_u8(thi, vshrq_n_u8(s, 4)));
#else
  uint8x16_t lo = vandq_u8(s, mask);
  uint8x16_t hi = vshrq_n_u8(s, 4);
  __asm__("vtbl.8 %e[v], {%q[t]}, %e[v]\n\tvtbl.8 %f[v], {%q[t]}, %f[v]" : [v] "+w"(lo) : [t] "w"(tlo));
  __asm__("vtbl.8 %e[v], {%q[t]}, %e[v]\n\tvtbl.8 %f[v], {%q[t]}, %f[v]" : [v] "+w"(hi) : [t] "w"(thi));
  return veorq_u8(lo, hi);
#endif
}
#define MABUR_RS_TAB(c) const uint8x16_t l##c = vld1q_u8(tb.lo[c]), h##c = vld1q_u8(tb.hi[c])
#define MABUR_RS_MUL(v, c) mul16(v, l##c, h##c, mask)
#endif

// One inverse butterfly: y ^= x; x ^= c*y. ACC: XOR the results into the
// outputs instead of storing them.
template <bool MUL, bool ACC>
MABUR_RS_INLINE void bfi(const Tables& tb, const uint8_t* xi, const uint8_t* yi, uint8_t* xo,
                         uint8_t* yo, uint8_t c, size_t w) {
  size_t i = 0;
#if MABUR_RS_NEON
  MABUR_RS_TAB(c);
  (void)lc; (void)hc;
  const uint8x16_t mask = vdupq_n_u8(15);
  for (; i + 16 <= w; i += 16) {
    uint8x16_t x = vld1q_u8(xi + i);
    uint8x16_t y = veorq_u8(vld1q_u8(yi + i), x);
    if (MUL) x = veorq_u8(x, MABUR_RS_MUL(y, c));
    if (ACC) {
      x = veorq_u8(x, vld1q_u8(xo + i));
      y = veorq_u8(y, vld1q_u8(yo + i));
    }
    vst1q_u8(xo + i, x);
    vst1q_u8(yo + i, y);
  }
#else
  (void)tb;
#endif
  for (; i < w; ++i) {
    uint8_t x = xi[i];
    uint8_t y = static_cast<uint8_t>(yi[i] ^ x);
    if (MUL) x ^= gf::mul(c, y);
    if (ACC) { x ^= xo[i]; y ^= yo[i]; }
    xo[i] = x;
    yo[i] = y;
  }
}
void bf_ifft(const Tables& tb, const uint8_t* xi, const uint8_t* yi, uint8_t* xo, uint8_t* yo,
             uint8_t c, size_t w, bool acc) {
  if (c) { if (acc) bfi<true, true>(tb, xi, yi, xo, yo, c, w); else bfi<true, false>(tb, xi, yi, xo, yo, c, w); }
  else { if (acc) bfi<false, true>(tb, xi, yi, xo, yo, c, w); else bfi<false, false>(tb, xi, yi, xo, yo, c, w); }
}

// One forward butterfly: x ^= c*y; y ^= x. NEEDY false: the y output is not wanted.
template <bool MUL, bool NEEDY>
MABUR_RS_INLINE void bff(const Tables& tb, const uint8_t* xi, const uint8_t* yi, uint8_t* xo,
                         uint8_t* yo, uint8_t c, size_t w) {
  size_t i = 0;
#if MABUR_RS_NEON
  MABUR_RS_TAB(c);
  (void)lc; (void)hc;
  const uint8x16_t mask = vdupq_n_u8(15);
  for (; i + 16 <= w; i += 16) {
    uint8x16_t x = vld1q_u8(xi + i);
    if (MUL || NEEDY) {
      const uint8x16_t y = vld1q_u8(yi + i);
      if (MUL) x = veorq_u8(x, MABUR_RS_MUL(y, c));
      if (NEEDY) vst1q_u8(yo + i, veorq_u8(y, x));
    }
    vst1q_u8(xo + i, x);
  }
#else
  (void)tb;
#endif
  for (; i < w; ++i) {
    uint8_t x = xi[i];
    const uint8_t y = yi[i];
    if (MUL) x ^= gf::mul(c, y);
    if (NEEDY) yo[i] = static_cast<uint8_t>(y ^ x);
    xo[i] = x;
  }
}
void bf_fft(const Tables& tb, const uint8_t* xi, const uint8_t* yi, uint8_t* xo, uint8_t* yo,
            uint8_t c, size_t w, bool need_y) {
  if (c) { if (need_y) bff<true, true>(tb, xi, yi, xo, yo, c, w); else bff<true, false>(tb, xi, yi, xo, yo, c, w); }
  else { if (need_y) bff<false, true>(tb, xi, yi, xo, yo, c, w); else bff<false, false>(tb, xi, yi, xo, yo, c, w); }
}

// Two inverse layers at once on four rows (skews B and C in the lower layer,
// A in the upper): half the loads and stores of four single butterflies,
// 2.7 against 3.5 us per butterfly on a 1344-byte row (Cortex-A7).
template <bool ACC>
MABUR_RS_INLINE void r4i(const Tables& tb, const uint8_t* i0, const uint8_t* i1, const uint8_t* i2,
                         const uint8_t* i3, uint8_t* o0, uint8_t* o1, uint8_t* o2, uint8_t* o3,
                         uint8_t A, uint8_t B, uint8_t C, size_t w) {
  size_t n = 0;
#if MABUR_RS_NEON
  MABUR_RS_TAB(A);
  MABUR_RS_TAB(B);
  MABUR_RS_TAB(C);
  const uint8x16_t mask = vdupq_n_u8(15);
  if (!ACC && i0 == o0 && i1 == o1 && i2 == o2 && i3 == o3) {
    // In place: four address registers, not eight.
    for (uint8_t* e = o0 + (w & ~size_t{15}); o0 != e; o0 += 16, o1 += 16, o2 += 16, o3 += 16) {
      uint8x16_t a = vld1q_u8(o0), b = vld1q_u8(o1), c = vld1q_u8(o2), d = vld1q_u8(o3);
      b = veorq_u8(b, a); a = veorq_u8(a, MABUR_RS_MUL(b, B));
      d = veorq_u8(d, c); c = veorq_u8(c, MABUR_RS_MUL(d, C));
      c = veorq_u8(c, a); a = veorq_u8(a, MABUR_RS_MUL(c, A));
      d = veorq_u8(d, b); b = veorq_u8(b, MABUR_RS_MUL(d, A));
      vst1q_u8(o0, a); vst1q_u8(o1, b); vst1q_u8(o2, c); vst1q_u8(o3, d);
    }
    i0 = o0; i1 = o1; i2 = o2; i3 = o3;
    w &= 15;
  }
  for (; n + 16 <= w; n += 16) {
    uint8x16_t a = vld1q_u8(i0 + n), b = vld1q_u8(i1 + n), c = vld1q_u8(i2 + n), d = vld1q_u8(i3 + n);
    b = veorq_u8(b, a); a = veorq_u8(a, MABUR_RS_MUL(b, B));
    d = veorq_u8(d, c); c = veorq_u8(c, MABUR_RS_MUL(d, C));
    c = veorq_u8(c, a); a = veorq_u8(a, MABUR_RS_MUL(c, A));
    d = veorq_u8(d, b); b = veorq_u8(b, MABUR_RS_MUL(d, A));
    if (ACC) {
      a = veorq_u8(a, vld1q_u8(o0 + n)); b = veorq_u8(b, vld1q_u8(o1 + n));
      c = veorq_u8(c, vld1q_u8(o2 + n)); d = veorq_u8(d, vld1q_u8(o3 + n));
    }
    vst1q_u8(o0 + n, a); vst1q_u8(o1 + n, b); vst1q_u8(o2 + n, c); vst1q_u8(o3 + n, d);
  }
#else
  (void)tb;
#endif
  for (; n < w; ++n) {
    uint8_t a = i0[n], b = i1[n], c = i2[n], d = i3[n];
    b ^= a; a ^= gf::mul(B, b); d ^= c; c ^= gf::mul(C, d);
    c ^= a; a ^= gf::mul(A, c); d ^= b; b ^= gf::mul(A, d);
    if (ACC) { a ^= o0[n]; b ^= o1[n]; c ^= o2[n]; d ^= o3[n]; }
    o0[n] = a; o1[n] = b; o2[n] = c; o3[n] = d;
  }
}

// Two forward layers at once. Z: skews A and B are zero, which holds for the
// first block of a transform at offset 0 and leaves one multiply of four.
template <bool Z>
MABUR_RS_INLINE void r4f(const Tables& tb, const uint8_t* i0, const uint8_t* i1, const uint8_t* i2,
                         const uint8_t* i3, uint8_t* o0, uint8_t* o1, uint8_t* o2, uint8_t* o3,
                         uint8_t A, uint8_t B, uint8_t C, size_t w) {
  size_t n = 0;
#if MABUR_RS_NEON
  MABUR_RS_TAB(A);
  MABUR_RS_TAB(B);
  MABUR_RS_TAB(C);
  (void)lA; (void)hA; (void)lB; (void)hB;
  const uint8x16_t mask = vdupq_n_u8(15);
  if (i0 == o0 && i1 == o1 && i2 == o2 && i3 == o3) {
    for (uint8_t* e = o0 + (w & ~size_t{15}); o0 != e; o0 += 16, o1 += 16, o2 += 16, o3 += 16) {
      uint8x16_t a = vld1q_u8(o0), b = vld1q_u8(o1), c = vld1q_u8(o2), d = vld1q_u8(o3);
      if (!Z) a = veorq_u8(a, MABUR_RS_MUL(c, A));
      c = veorq_u8(c, a);
      if (!Z) b = veorq_u8(b, MABUR_RS_MUL(d, A));
      d = veorq_u8(d, b);
      if (!Z) a = veorq_u8(a, MABUR_RS_MUL(b, B));
      b = veorq_u8(b, a); c = veorq_u8(c, MABUR_RS_MUL(d, C)); d = veorq_u8(d, c);
      if (!Z) vst1q_u8(o0, a);
      vst1q_u8(o1, b); vst1q_u8(o2, c); vst1q_u8(o3, d);
    }
    i0 = o0; i1 = o1; i2 = o2; i3 = o3;
    w &= 15;
  }
  for (; n + 16 <= w; n += 16) {
    uint8x16_t a = vld1q_u8(i0 + n), b = vld1q_u8(i1 + n), c = vld1q_u8(i2 + n), d = vld1q_u8(i3 + n);
    if (!Z) a = veorq_u8(a, MABUR_RS_MUL(c, A));
    c = veorq_u8(c, a);
    if (!Z) b = veorq_u8(b, MABUR_RS_MUL(d, A));
    d = veorq_u8(d, b);
    if (!Z) a = veorq_u8(a, MABUR_RS_MUL(b, B));
    b = veorq_u8(b, a); c = veorq_u8(c, MABUR_RS_MUL(d, C)); d = veorq_u8(d, c);
    vst1q_u8(o0 + n, a); vst1q_u8(o1 + n, b); vst1q_u8(o2 + n, c); vst1q_u8(o3 + n, d);
  }
#else
  (void)tb;
#endif
  for (; n < w; ++n) {
    uint8_t a = i0[n], b = i1[n], c = i2[n], d = i3[n];
    if (!Z) a ^= gf::mul(A, c);
    c ^= a;
    if (!Z) b ^= gf::mul(A, d);
    d ^= b;
    if (!Z) a ^= gf::mul(B, b);
    b ^= a; c ^= gf::mul(C, d); d ^= c;
    o0[n] = a; o1[n] = b; o2[n] = c; o3[n] = d;
  }
}

void xor_into(uint8_t* d, const uint8_t* s, size_t w) {
  size_t i = 0;
#if MABUR_RS_NEON
  for (; i + 16 <= w; i += 16) vst1q_u8(d + i, veorq_u8(vld1q_u8(d + i), vld1q_u8(s + i)));
#endif
  for (; i < w; ++i) d[i] ^= s[i];
}

}  // namespace

bool shape_ok(int k, int r) { return k >= 1 && r >= 1 && r <= 128 && k + pow2ceil(r) <= 256; }

int max_repairs(int k) {
  if (k < 1 || k > 255) return 0;
  int m = 128;
  while (k + m > 256) m >>= 1;
  return m;
}

void encode(const uint8_t* const* src, int k, uint8_t* const* out, int r, size_t len) {
  const Tables& tb = tables();
  const int m = pow2ceil(r);
  int t = 0;
  while ((1 << t) < m) ++t;
  // The sources are taken m at a time (chunk c sits on points (c+1)*m ..):
  // each chunk goes back to the m coefficients of the polynomial through it,
  // the chunks' coefficients are XORed, and one forward transform at offset 0
  // gives the repairs. All of it runs on one strip of the symbols at a time,
  // sized so the 2m work rows fill half the L1 cache and the strips of the
  // sources and repairs fit beside them.
  const size_t W = std::min(std::max<size_t>(128, (8192 / static_cast<size_t>(m)) & ~size_t{15}), len);
  static thread_local std::vector<uint8_t> scratch;
  scratch.resize((2 * static_cast<size_t>(m) + 2) * W);
  uint8_t* const work = scratch.data();
  uint8_t* const tmp = work + static_cast<size_t>(m) * W;
  uint8_t* const zero = tmp + static_cast<size_t>(m) * W;
  uint8_t* const junk = zero + W;
  std::memset(zero, 0, W);
  auto wr = [&](int i) { return work + static_cast<size_t>(i) * W; };
  auto tr = [&](int i) { return tmp + static_cast<size_t>(i) * W; };
  const int chunks = (k + m - 1) / m;
  for (size_t col = 0; col < len; col += W) {
    const size_t w = std::min(W, len - col);
    for (int c = 0; c < chunks; ++c) {
      const int base = c * m, cnt = std::min(m, k - base), off = (c + 1) * m;
      const bool sum = c > 0;  // later chunks are XORed into work at their last layer
      if (t == 0) {
        if (sum) xor_into(wr(0), src[base] + col, w);
        else std::memcpy(wr(0), src[base] + col, w);
        continue;
      }
      int live = cnt;  // rows at and past live are zero and not stored yet
      auto in = [&](int row, bool first) -> const uint8_t* {
        if (row >= live) return zero;
        if (first) return src[base + row] + col;
        return sum ? tr(row) : wr(row);
      };
      auto to = [&](int row, bool last) -> uint8_t* { return (sum && !last) ? tr(row) : wr(row); };
      int j = 0;
      if (t & 1) {  // an odd layer count: one single layer first
        const bool last = t == 1;
        for (int b = 0; b < live; b += 2)
          bf_ifft(tb, in(b, true), in(b + 1, true), to(b, last), to(b + 1, last),
                  tb.skew[0][b ^ off], w, sum && last);
        live = (live + 1) & ~1;
        j = 1;
      }
      for (; j < t; j += 2) {
        const int s = 1 << j;
        const bool first = j == 0, last = j + 2 == t;
        for (int b = 0; b < live; b += 4 * s) {
          const uint8_t A = tb.skew[j + 1][b ^ off], B = tb.skew[j][b ^ off],
                        C = tb.skew[j][(b + 2 * s) ^ off];
          for (int i = 0; i < s && b + i < live; ++i) {
            const int x = b + i;
            if (sum && last)
              r4i<true>(tb, in(x, first), in(x + s, first), in(x + 2 * s, first), in(x + 3 * s, first),
                        wr(x), wr(x + s), wr(x + 2 * s), wr(x + 3 * s), A, B, C, w);
            else
              r4i<false>(tb, in(x, first), in(x + s, first), in(x + 2 * s, first), in(x + 3 * s, first),
                         to(x, last), to(x + s, last), to(x + 2 * s, last), to(x + 3 * s, last), A, B, C, w);
          }
        }
        live = (live + 4 * s - 1) / (4 * s) * (4 * s);
      }
    }
    if (t == 0) {
      std::memcpy(out[0] + col, wr(0), w);
      continue;
    }
    // The last layers write straight into the repair rows; rows past r go nowhere.
    auto dst = [&](int row, bool last) -> uint8_t* {
      return !last ? wr(row) : (row < r ? out[row] + col : junk);
    };
    int j = t - 1;
    for (; j >= 1; j -= 2) {  // layers j and j - 1
      const int s = 1 << (j - 1);
      const bool last = j == 1;
      for (int b = 0; b < r; b += 4 * s) {
        const uint8_t A = tb.skew[j][b], B = tb.skew[j - 1][b], C = tb.skew[j - 1][b + 2 * s];
        for (int i = 0; i < s; ++i) {
          const int x = b + i;
          if (b == 0)
            r4f<true>(tb, wr(x), wr(x + s), wr(x + 2 * s), wr(x + 3 * s), dst(x, last), dst(x + s, last),
                      dst(x + 2 * s, last), dst(x + 3 * s, last), A, B, C, w);
          else
            r4f<false>(tb, wr(x), wr(x + s), wr(x + 2 * s), wr(x + 3 * s), dst(x, last), dst(x + s, last),
                       dst(x + 2 * s, last), dst(x + 3 * s, last), A, B, C, w);
        }
      }
    }
    if (j == 0)
      for (int b = 0; b < r; b += 2) {
        const bool need_y = b + 1 < r;
        bf_fft(tb, wr(b), wr(b + 1), out[b] + col, need_y ? out[b + 1] + col : junk,
               tb.skew[0][b], w, need_y);
      }
  }
}

const uint8_t* coeff_row(int k, int r, int j) {
  if (!shape_ok(k, r) || j < 0 || j >= r) return nullptr;
  static std::mutex mu;
  static std::map<int, std::vector<uint8_t>> cache;  // rows are never removed
  std::lock_guard<std::mutex> g(mu);
  auto it = cache.find(k << 8 | r);
  if (it == cache.end()) {
    // The repairs of the k unit symbols are the columns of the matrix.
    const size_t len = (static_cast<size_t>(k) + 15) & ~size_t{15};
    std::vector<uint8_t> s(static_cast<size_t>(k) * len, 0), o(static_cast<size_t>(r) * len);
    std::vector<const uint8_t*> sp(static_cast<size_t>(k));
    std::vector<uint8_t*> op(static_cast<size_t>(r));
    for (int i = 0; i < k; ++i) {
      s[static_cast<size_t>(i) * len + static_cast<size_t>(i)] = 1;
      sp[static_cast<size_t>(i)] = s.data() + static_cast<size_t>(i) * len;
    }
    for (int q = 0; q < r; ++q) op[static_cast<size_t>(q)] = o.data() + static_cast<size_t>(q) * len;
    encode(sp.data(), k, op.data(), r, len);
    std::vector<uint8_t> rows(static_cast<size_t>(r) * static_cast<size_t>(k));
    for (int q = 0; q < r; ++q)
      std::memcpy(rows.data() + static_cast<size_t>(q) * static_cast<size_t>(k), op[static_cast<size_t>(q)],
                  static_cast<size_t>(k));
    it = cache.emplace(k << 8 | r, std::move(rows)).first;
  }
  return it->second.data() + static_cast<size_t>(j) * static_cast<size_t>(k);
}

}  // namespace mabur::rs
