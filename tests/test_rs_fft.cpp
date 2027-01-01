#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include "mabur/gf256.h"
#include "mabur/rs_fft.h"
#include "mtest.h"

using namespace mabur;

namespace {
using Mat = std::vector<std::vector<uint8_t>>;

bool invertible(Mat a) {
  const size_t n = a.size();
  for (size_t c = 0; c < n; ++c) {
    size_t p = c;
    while (p < n && a[p][c] == 0) ++p;
    if (p == n) return false;
    std::swap(a[p], a[c]);
    const uint8_t iv = gf::inv(a[c][c]);
    for (size_t r = c + 1; r < n; ++r) {
      const uint8_t f = gf::mul(a[r][c], iv);
      if (f) for (size_t x = c; x < n; ++x) a[r][x] ^= gf::mul(f, a[c][x]);
    }
  }
  return true;
}

// The equations left when the sources in `lost` are missing and the repairs
// in `have` arrived: solvable exactly when this matrix is invertible.
Mat sub(int k, int r, const std::vector<int>& have, const std::vector<int>& lost) {
  Mat a;
  for (int j : have) {
    const uint8_t* row = rs::coeff_row(k, r, j);
    a.emplace_back();
    for (int i : lost) a.back().push_back(row[i]);
  }
  return a;
}
}  // namespace

TEST(every_loss_pattern_of_the_small_codes_is_solvable) {
  long bad = 0, tested = 0;
  for (int k = 1; k <= 7; ++k)
    for (int r = 1; r <= 6; ++r)
      for (unsigned sm = 1; sm < (1u << k); ++sm)
        for (unsigned rm = 1; rm < (1u << r); ++rm) {
          if (__builtin_popcount(sm) != __builtin_popcount(rm)) continue;
          std::vector<int> lost, have;
          for (int i = 0; i < k; ++i) if (sm >> i & 1) lost.push_back(i);
          for (int j = 0; j < r; ++j) if (rm >> j & 1) have.push_back(j);
          ++tested;
          if (!invertible(sub(k, r, have, lost))) ++bad;
        }
  CHECK(tested > 5000);
  CHECK(bad == 0);
}

TEST(random_loss_patterns_of_frame_sized_codes_are_solvable) {
  const int grid[][2] = {{29, 8}, {33, 17}, {52, 26}, {90, 45}, {128, 64}, {128, 128}, {192, 64}, {255, 1}};
  std::mt19937 rng(7);
  long bad = 0;
  for (auto& g : grid) {
    const int k = g[0], r = g[1];
    std::vector<int> si(static_cast<size_t>(k)), ri(static_cast<size_t>(r));
    for (int i = 0; i < k; ++i) si[static_cast<size_t>(i)] = i;
    for (int i = 0; i < r; ++i) ri[static_cast<size_t>(i)] = i;
    for (int trial = 0; trial < 60; ++trial) {
      // Half the trials lose as many sources as the frame has repairs.
      const int e = trial & 1 ? std::min(k, r)
                              : 1 + static_cast<int>(rng() % static_cast<unsigned>(std::min(k, r)));
      std::shuffle(si.begin(), si.end(), rng);
      std::shuffle(ri.begin(), ri.end(), rng);
      if (!invertible(sub(k, r, {ri.begin(), ri.begin() + e}, {si.begin(), si.begin() + e}))) ++bad;
    }
  }
  CHECK(bad == 0);
}

TEST(the_repairs_are_the_weights_times_the_sources) {
  const int grid[][2] = {{1, 1}, {2, 1}, {1, 3}, {5, 3}, {16, 8}, {33, 16}, {33, 17}, {52, 26}, {128, 64}};
  std::mt19937 rng(3);
  for (auto& g : grid)
    for (size_t len : {size_t{16}, size_t{100}, size_t{1344}}) {
      const int k = g[0], r = g[1];
      std::vector<std::vector<uint8_t>> s(static_cast<size_t>(k), std::vector<uint8_t>(len)),
          o(static_cast<size_t>(r), std::vector<uint8_t>(len)), want(len);
      std::vector<const uint8_t*> sp;
      std::vector<uint8_t*> op;
      for (auto& v : s) { for (auto& b : v) b = static_cast<uint8_t>(rng()); sp.push_back(v.data()); }
      for (auto& v : o) op.push_back(v.data());
      rs::encode(sp.data(), k, op.data(), r, len);
      for (int j = 0; j < r; ++j) {
        std::vector<uint8_t> w(len);
        gf::lincomb_rows(w.data(), sp.data(), rs::coeff_row(k, r, j), k, len);
        CHECK(w == o[static_cast<size_t>(j)]);
      }
    }
}

TEST(one_repair_is_the_xor_of_the_sources) {
  for (int k : {1, 2, 9, 255}) {
    const uint8_t* row = rs::coeff_row(k, 1, 0);
    REQUIRE(row != nullptr);
    for (int i = 0; i < k; ++i) CHECK(row[i] == 1);
  }
}

TEST(shapes_the_code_lacks_are_refused) {
  CHECK(rs::shape_ok(128, 128));
  CHECK(rs::shape_ok(192, 64));
  CHECK(!rs::shape_ok(129, 65));
  CHECK(!rs::shape_ok(0, 1));
  CHECK(!rs::shape_ok(1, 0));
  CHECK(!rs::shape_ok(1, 129));
  CHECK(rs::max_repairs(128) == 128);
  CHECK(rs::max_repairs(129) == 64);
  CHECK(rs::max_repairs(255) == 1);
  CHECK(rs::max_repairs(256) == 0);
  CHECK(rs::coeff_row(129, 65, 0) == nullptr);
  CHECK(rs::coeff_row(8, 4, 4) == nullptr);
  CHECK(rs::coeff_row(8, 4, -1) == nullptr);
}

MTEST_MAIN
