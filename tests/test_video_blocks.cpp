#include <array>
#include <cstdint>
#include <map>
#include <vector>

#include "mtest.h"
#include "mabur/frame_wire.h"
#include "mabur/frag.h"
#include "mabur/sbi.h"
#include "mabur/sw_wire.h"
#include "mabur/uep_decoder.h"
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

// A frame over one window of packets goes out as parts, each its own FEC
// frame with its own number and counts; the parts decode back to the frame
// with one whole part's worth of sources lost short of its repairs.
TEST(a_big_frame_is_cut_into_parts_that_each_carry_their_counts) {
  UepEncoder enc(video_layers(1, 0.5), 15);
  std::vector<uint8_t> unit(framewire::kFrameHdrLen + 300000);
  framewire::pack_frame_hdr(framewire::FrameHdr{}, unit.data());
  for (size_t i = framewire::kFrameHdrLen; i < unit.size(); ++i) unit[i] = static_cast<uint8_t>(i * 7);
  const auto bodies = enc.add_frame(0, unit.data(), unit.size(), 1);
  // 300008 bytes: 220 packets, two parts of 110 sources and 55 repairs.
  std::map<uint16_t, std::array<int, 2>> parts;   // frame number -> sources, repairs seen
  size_t len0 = bodies.front().body.size();
  UepDecoder dec(video_layers(1, 0.5));
  std::vector<uint8_t> got;
  int k = 0;
  for (const auto& b : bodies) {
    CHECK(b.body.size() == len0);
    sw::SwHeader h;
    REQUIRE(sw::parse_header(b.body.data() + SBI_HDR_LEN + 2, b.body.size() - SBI_HDR_LEN - 2, &h));
    REQUIRE(h.frame);
    CHECK(h.window_len == 110 && (h.repair_key & 0xFF) == 55);
    ++parts[static_cast<uint16_t>(h.repair_key >> 16)][h.repair ? 1 : 0];
    // Every third source is lost; the repairs make up for it.
    if (!h.repair && ++k % 3 == 0) continue;
    for (const auto& f : dec.add_body(b.body.data(), b.body.size(), 1))
      got.insert(got.end(), f.frag.begin() + Fragmenter::kHdrLen, f.frag.end());
  }
  REQUIRE(parts.size() == 2);
  for (const auto& [no, c] : parts) CHECK(c[0] == 110 && c[1] == 55);
  CHECK(got.size() == unit.size());
}

TEST(other_sizes_are_unknown) {
  for (int bp : {-1, 0, 345, 347, 693, 1326, 1389, 1391, 65535}) CHECK(video_blocks_for(bp) == 0);
  const uint8_t short_body[5] = {};
  CHECK(sbi_peek_block_payload(short_body, sizeof short_body) == -1);
}

MTEST_MAIN
