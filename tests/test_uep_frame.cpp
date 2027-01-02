#include <algorithm>
#include <cstring>
#include <map>
#include <random>
#include "mtest.h"
#include "mabur/frame_wire.h"
#include "mabur/uep_decoder.h"
#include "mabur/uep_encoder.h"
using namespace mabur;

namespace {
std::array<UepLayerCfg, 2> frame_layers() {
  std::array<UepLayerCfg, 2> l{};
  for (auto& c : l) {
    c.fec.symbol_size = 164;
    c.fec.window = 128;
    c.fec.overhead = 0.5;
  }
  return l;
}

std::vector<uint8_t> mk_frame_unit(uint16_t frame_id, uint32_t pts,
                                   size_t payload_len, uint8_t fill) {
  std::vector<uint8_t> v(framewire::kFrameHdrLen + payload_len);
  framewire::FrameHdr h;
  h.frame_id = frame_id;
  h.pts_us = pts;
  framewire::pack_frame_hdr(h, v.data());
  for (size_t i = 0; i < payload_len; ++i)
    v[framewire::kFrameHdrLen + i] = static_cast<uint8_t>(fill + i);
  return v;
}

// A frame of exactly n full video packets.
std::vector<uint8_t> mk_frame_of(int n, uint8_t fill) {
  const int usable = kVideoSymbolSize - 2 - static_cast<int>(Fragmenter::kHdrLen);
  return mk_frame_unit(fill, 0, static_cast<size_t>(n * usable) - framewire::kFrameHdrLen, fill);
}

sw::SwHeader header_of(const UepBody& b) {
  sw::SwHeader h;
  REQUIRE(sw::verify(b.body.data(), b.body.size(), &h));
  return h;
}

// The frame bytes in the fragments the decoder put out, in fragment order.
std::vector<uint8_t> frame_bytes(const std::vector<DecodedFrag>& pkts) {
  std::map<uint16_t, std::vector<uint8_t>> chunks;
  for (auto& p : pkts)
    chunks[static_cast<uint16_t>(p.frag[2] | (p.frag[3] << 8))]
        .assign(p.frag.begin() + Fragmenter::kHdrLen, p.frag.end());
  std::vector<uint8_t> out;
  for (auto& [i, c] : chunks) out.insert(out.end(), c.begin(), c.end());
  return out;
}
}  // namespace

TEST(add_frame_roundtrips_through_decoder) {
  UepEncoder enc(frame_layers());
  UepDecoder dec(frame_layers());

  // 60 KB frame on layer 1 — >255 fragments, impossible in the u8-idx FRAG
  // format the frame path replaced.
  auto unit = mk_frame_unit(7, 1000000, 60 * 1024, 0x10);
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1);
  REQUIRE(!bodies.empty());

  // Reassemble from the RAW fragments the decoder emits (6-byte FRAG header).
  std::map<uint16_t, std::vector<uint8_t>> chunks;
  uint16_t count = 0;
  for (auto& b : bodies) {
    auto pkts = dec.add_body(b.body.data(), b.body.size(), 1);
    for (auto& p : pkts) {
      REQUIRE(p.stream_id == 1);
      REQUIRE(p.frag.size() >= 6);
      uint16_t idx = static_cast<uint16_t>(p.frag[2] | (p.frag[3] << 8));
      count = static_cast<uint16_t>(p.frag[4] | (p.frag[5] << 8));
      chunks[idx].assign(p.frag.begin() + 6, p.frag.end());
    }
  }
  REQUIRE(count > 255);
  REQUIRE(chunks.size() == count);
  std::vector<uint8_t> got;
  for (uint16_t i = 0; i < count; ++i)
    got.insert(got.end(), chunks[i].begin(), chunks[i].end());
  CHECK(got == unit);
}

TEST(add_frame_frame_end_flush_seals_tail) {
  // Two frames whose sizes don't align to the symbol size: without the
  // frame-end flush, frame 1's tail symbol would only seal when frame 2
  // arrives. With it, each add_frame's bodies alone reconstruct the frame.
  UepEncoder enc(frame_layers());
  for (int fi = 0; fi < 2; ++fi) {
    UepDecoder dec(frame_layers());
    auto unit = mk_frame_unit(static_cast<uint16_t>(fi), 1000 * fi, 5000 + 37 * fi, 0x20);
    auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1);
    size_t bytes = 0;
    std::map<uint16_t, std::vector<uint8_t>> chunks;
    for (auto& b : bodies)
      for (auto& p : dec.add_body(b.body.data(), b.body.size(), 1))
        chunks[static_cast<uint16_t>(p.frag[2] | (p.frag[3] << 8))]
            .assign(p.frag.begin() + 6, p.frag.end());
    for (auto& [i, c] : chunks) bytes += c.size();
    CHECK(bytes == unit.size());  // tail sealed — nothing waiting on frame 2
  }
}

TEST(add_frame_shed_layer_drops) {
  UepEncoder enc(frame_layers());
  enc.set_shed(1, true);
  auto unit = mk_frame_unit(1, 0, 1000, 0);
  CHECK(enc.add_frame(1, unit.data(), unit.size(), 1).empty());
  CHECK(enc.dropped(1) == 1);
}

TEST(uep_drop_if_shed_books_drop_without_encoding) {
  std::array<UepLayerCfg, 2> l{};
  for (auto& c : l) {
    c.fec.symbol_size = 164;
    c.fec.window = 32;
    c.fec.overhead = 0.5;
  }
  UepEncoder enc(l);

  CHECK(!enc.drop_if_shed(1));            // not shed: no-op
  CHECK(enc.dropped(1) == 0);

  enc.set_shed(1, true);
  CHECK(enc.drop_if_shed(1));             // shed: true + booked
  CHECK(enc.dropped(1) == 1);
  CHECK(!enc.drop_if_shed(0));            // other layers unaffected
  CHECK(enc.dropped(0) == 0);

  enc.set_shed(1, false);
  CHECK(!enc.drop_if_shed(1));
  CHECK(enc.dropped(1) == 1);             // count sticks
}

TEST(repairs_never_reach_another_frame) {
  for (int sid : {0, 1}) {
    UepEncoder enc(video_layers(0.5));
    uint8_t fill = 0;
    for (int n : {1, 11, 1, 90, 128, 129, 300}) {
      const auto unit = mk_frame_of(n, ++fill);
      std::vector<sw::SwHeader> src, rep;
      for (auto& b : enc.add_frame(sid, unit.data(), unit.size(), 1)) {
        const auto h = header_of(b);
        CHECK(h.sid == sid);
        (h.repair ? rep : src).push_back(h);
      }
      REQUIRE(src.size() == static_cast<size_t>(n));
      CHECK(rep.size() == static_cast<size_t>((n + 1) / 2));
      for (auto& h : rep) {
        CHECK(static_cast<int32_t>(h.seq - src.front().seq) >= 0);
        CHECK(static_cast<int32_t>(h.seq + h.window_len - (src.back().seq + 1)) <= 0);
        if (n <= 128) CHECK(h.window_len == n);
      }
    }
  }
}

TEST(a_lost_one_packet_frame_is_solved_by_its_own_repair) {
  UepEncoder enc(video_layers(0.5));
  UepDecoder dec(video_layers(0.5));
  const auto f0 = mk_frame_of(3, 1), f1 = mk_frame_of(1, 2);
  for (auto& b : enc.add_frame(0, f0.data(), f0.size(), 1))
    dec.add_body(b.body.data(), b.body.size(), 1);
  const auto bodies = enc.add_frame(0, f1.data(), f1.size(), 2);
  REQUIRE(bodies.size() == 2);
  REQUIRE(!header_of(bodies[0]).repair);  // the lost one
  REQUIRE(header_of(bodies[1]).repair);
  CHECK(frame_bytes(dec.add_body(bodies[1].body.data(), bodies[1].body.size(), 2)) == f1);
}

// A repair that also covered the lost frame would have more unknowns than
// the frame has repairs, and one lost packet would take this frame too.
TEST(a_frame_after_a_fully_lost_one_is_solved_by_its_own_repairs) {
  UepEncoder enc(video_layers(0.5));
  UepDecoder dec(video_layers(0.5));
  std::vector<DecodedFrag> got;
  std::vector<uint8_t> unit;
  for (int f = 0; f < 3; ++f) {
    unit = mk_frame_of(11, static_cast<uint8_t>(f + 1));
    const auto bodies = enc.add_frame(0, unit.data(), unit.size(), 1);
    REQUIRE(bodies.size() == 17);
    got.clear();
    for (size_t i = 0; i < bodies.size(); ++i) {
      if (f == 1 || (f == 2 && i == 2)) continue;
      for (auto& d : dec.add_body(bodies[i].body.data(), bodies[i].body.size(), 1))
        got.push_back(d);
    }
  }
  CHECK(frame_bytes(got) == unit);
}

// With a floor of 6 repairs a frame of any size survives six packets lost in
// a row, which is one lost aggregate; without it a 4-packet frame at
// overhead 0.25 has one repair. Overhead 0 stays without repairs.
TEST(a_repair_floor_lets_a_small_frame_survive_six_lost_in_a_row) {
  for (int n : {1, 4, 17}) {
    for (int first = 0; first + 6 <= n + 6; ++first) {
      UepEncoder enc(video_layers(0.25));
      UepDecoder dec(video_layers(0.25));
      enc.set_min_repairs(6);
      // A frame before it: a decoder does not start on a repair.
      const auto lead = mk_frame_of(2, 99);
      for (auto& b : enc.add_frame(1, lead.data(), lead.size(), 1))
        dec.add_body(b.body.data(), b.body.size(), 1);
      const auto unit = mk_frame_of(n, static_cast<uint8_t>(n));
      const auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1);
      REQUIRE(bodies.size() == static_cast<size_t>(n + 6));
      std::vector<DecodedFrag> got;
      for (int i = 0; i < n + 6; ++i) {
        if (i >= first && i < first + 6) continue;
        for (auto& d : dec.add_body(bodies[static_cast<size_t>(i)].body.data(),
                                    bodies[static_cast<size_t>(i)].body.size(), 1))
          got.push_back(d);
      }
      CHECK(frame_bytes(got) == unit);
    }
  }
  UepEncoder plain(video_layers(0.25));
  const auto u4 = mk_frame_of(4, 9);
  CHECK(plain.add_frame(1, u4.data(), u4.size(), 1).size() == 5);
  UepEncoder off(video_layers(0.0));
  off.set_min_repairs(6);
  CHECK(off.add_frame(1, u4.data(), u4.size(), 1).size() == 4);
}

MTEST_MAIN
