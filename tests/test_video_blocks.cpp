#include <cstdint>
#include <vector>

#include "mtest.h"
#include "mabur/frame_wire.h"
#include "mabur/uep_encoder.h"
#include "mabur/video_blocks.h"
using namespace mabur;

TEST(every_block_count_fills_the_same_packet) {
  for (int n : {1, 2, 4}) {
    const auto l = video_layers(n, 0.5);
    UepEncoder enc(l, 15);
    std::vector<uint8_t> unit(framewire::kFrameHdrLen + 20000);
    framewire::pack_frame_hdr(framewire::FrameHdr{}, unit.data());
    const auto bodies = enc.add_frame(0, unit.data(), unit.size(), 1);
    REQUIRE(!bodies.empty());
    // One block per packet cuts the frame into equal packets: 15 sources
    // of 20008 bytes, and their repairs, all one size and none padded out.
    if (n == 1) {
      for (const auto& b : bodies) CHECK(b.body.size() == 1371);
    } else {
      CHECK(bodies.front().body.size() == 1405);
    }
    const int bp = sbi_peek_block_payload(bodies.front().body.data(), bodies.front().body.size());
    // A block cut short names its own length, which no block count matches.
    CHECK(bp == (n == 1 ? 1371 - SBI_HDR_LEN - 2
                        : static_cast<int>(sw::kSwHeaderLen) + video_symbol_size(n)));
    CHECK(video_blocks_for(bp) == (n == 1 ? 0 : n));
  }
  CHECK(video_symbol_size(1) == 1376);
  CHECK(video_symbol_size(2) == 680);
  CHECK(video_symbol_size(4) == 332);
}

TEST(other_sizes_are_unknown) {
  for (int bp : {-1, 0, 345, 347, 693, 1326, 1389, 1391, 65535}) CHECK(video_blocks_for(bp) == 0);
  const uint8_t short_body[5] = {};
  CHECK(sbi_peek_block_payload(short_body, sizeof short_body) == -1);
}

MTEST_MAIN
