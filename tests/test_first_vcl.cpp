// Host test for drone/venc_rkmpi/first_vcl.h: the slice NAL that decides a
// frame's IDR / droppable flag must be found behind the parameter sets.
#include <vector>

#include "first_vcl.h"
#include "mtest.h"

namespace {
void nal(std::vector<uint8_t>& au, int type, bool long_sc = true) {
  if (long_sc) au.push_back(0);
  for (int b : {0, 0, 1, type << 1, 1, 0xAA, 0xBB}) au.push_back(static_cast<uint8_t>(b));
}
int first_type(const std::vector<uint8_t>& au) {
  const long o = first_vcl_offset(au.data(), au.size());
  return o < 0 ? -1 : (au[static_cast<size_t>(o)] >> 1) & 0x3F;
}
}  // namespace

TEST(idr_behind_parameter_sets) {
  std::vector<uint8_t> au;
  for (int t : {32, 33, 34, 39, 19}) nal(au, t);
  CHECK(first_type(au) == 19);
}

TEST(plain_slices_with_either_start_code) {
  for (bool long_sc : {true, false})
    for (int t : {0, 1, 2}) {
      std::vector<uint8_t> au;
      nal(au, t, long_sc);
      CHECK(first_type(au) == t);
    }
}

TEST(no_slice_and_short_input) {
  std::vector<uint8_t> au;
  CHECK(first_type(au) == -1);
  nal(au, 32);
  CHECK(first_type(au) == -1);
  const std::vector<uint8_t> cut{0, 0, 0, 1};
  CHECK(first_type(cut) == -1);
}

MTEST_MAIN
