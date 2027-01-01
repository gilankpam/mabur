#pragma once
#include <cstddef>
#include <cstdint>
namespace mabur::rs {
// Reed-Solomon over GF(2^8) (the field of gf256.h) for one frame: k source
// symbols get r repair symbols, and any k of the k + r rebuild the frame.
// The repairs are built together by an additive FFT (Lin/Chung/Han basis), so
// the cost grows with k * log2(r) where a weighted sum per repair costs k * r.
//
// The code: m = r rounded up to a power of two; field element i is point i;
// the repairs are the values on points 0..r-1 of the polynomial of degree
// below (the point count - m) whose values on points m..m+k-1 are the sources
// and zero on the points after them. A shape needs k + m <= 256.

// True when a frame of k sources can have r repairs.
bool shape_ok(int k, int r);
// The most repairs a frame of k sources can have (0 when it can have none).
int max_repairs(int k);

// Builds all r repairs. src is k rows and out r rows of len bytes each; out
// rows may not overlap src. len a multiple of 16 keeps the SIMD kernels off
// their scalar tail. The shape must pass shape_ok.
void encode(const uint8_t* const* src, int k, uint8_t* const* out, int r, size_t len);

// The same code as weights, for a decoder that solves linear equations:
// repair j = sum over i of row[i] * source i. k bytes, valid for the life of
// the process, built once per shape; nullptr for a shape the code lacks.
const uint8_t* coeff_row(int k, int r, int j);
}  // namespace mabur::rs
