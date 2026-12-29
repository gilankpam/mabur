// Loss-injection matrix for the sliding-window FEC through the full UEP
// pipeline (UepEncoder -> lossy channel -> UepDecoder). Replaces the retired
// block-FEC time-diversity buffer matrix: each frame carries the repairs that
// solve it, so sources never wait — the checks here pin delivery under the
// same random/burst loss the old scheme was built for.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <thread>
#include <random>
#include <vector>

#include "frame_fixture.h"
#include "mabur/sbi.h"
#include "mabur/sw_wire.h"
#include "mabur/frame_wire.h"
#include "mabur/uep_decoder.h"
#include "mabur/uep_encoder.h"
#include "mabur/video_blocks.h"
#include "mtest.h"

using namespace mabur;

namespace {

// sent/delivered count whole UNITS (frames): the encoder fragments each unit
// and the decoder emits raw fragments, so delivery is measured by units the
// receiver can fully reassemble — mtest::FragCollector does that assembly, the
// same job FrameStream does on the GS.
struct SimResult {
  uint64_t sent = 0, delivered = 0;
  uint64_t bodies = 0, bodies_dropped = 0;
};

// One frame unit for `stream`: FrameHdr + one Annex-B NAL whose type matches
// the layer (type 32 = VPS -> critical/stream 0; type 1 = TRAIL_R with
// nuh_temporal_id_plus1 = stream for stream 1), then random payload.
std::vector<uint8_t> make_unit(int stream, uint32_t frame_id, size_t paylen,
                               std::mt19937& rng) {
  std::vector<uint8_t> unit(framewire::kFrameHdrLen);
  framewire::FrameHdr h;
  h.frame_id = static_cast<uint16_t>(frame_id);
  h.flags = stream == 0 ? framewire::kFlagIdr : 0;
  h.pts_us = frame_id * 16667u;
  framewire::pack_frame_hdr(h, unit.data());
  for (uint8_t b : {0x00, 0x00, 0x00, 0x01}) unit.push_back(b);
  if (stream == 0) {
    unit.push_back(32 << 1);  // VPS -> critical
    unit.push_back(1);
  } else {
    unit.push_back(1 << 1);   // TRAIL_R
    unit.push_back(static_cast<uint8_t>(stream));  // tid_plus1 -> stream 1..3
  }
  while (unit.size() < framewire::kFrameHdrLen + paylen)
    unit.push_back(static_cast<uint8_t>(rng()));
  return unit;
}

std::array<UepLayerCfg, 2> layers_for(int symbol_size, int bpb_base, int window) {
  std::array<UepLayerCfg, 2> layers{};
  const int bpb[2] = {bpb_base, bpb_base * 2};
  for (int s = 0; s < 2; ++s) {
    layers[static_cast<size_t>(s)].fec = SwConfig{symbol_size, window, 0.5};
    layers[static_cast<size_t>(s)].blocks_per_body = bpb[s];
  }
  return layers;
}

SimResult run_sim(const std::array<UepLayerCfg, 2>& layers, int n_frames,
                  double drop_pct, int burst_len) {
  UepEncoder enc(layers, /*flush_ms=*/15);
  UepDecoder dec(layers);

  std::mt19937 drop_rng(7);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  int burst_left = 0;
  SimResult r;
  auto keep = [&]() {
    ++r.bodies;
    if (burst_left > 0) { --burst_left; ++r.bodies_dropped; return false; }
    if (u(drop_rng) * 100.0 < drop_pct) {
      ++r.bodies_dropped;
      if (burst_len > 1) burst_left = burst_len - 1;
      return false;
    }
    return true;
  };

  std::mt19937 rng(42);
  uint64_t now = 1000;
  mtest::FragCollector got;
  auto consume = [&](std::vector<UepBody>& bodies) {
    for (auto& b : bodies)
      if (keep())
        for (auto& d : dec.add_body(b.body.data(), b.body.size(), now)) got.add(d);
  };
  for (int i = 0; i < n_frames; ++i) {
    const size_t paylen = (i % 7 == 6) ? 300 : 40000;
    auto unit = make_unit(/*stream=*/1, static_cast<uint32_t>(i), paylen, rng);
    ++r.sent;
    auto bodies = enc.add_frame(1, unit.data(), unit.size(), now);
    consume(bodies);
    if (i % 30 == 29) {
      now += 15;
      auto flushed = enc.poll(now);
      consume(flushed);
    }
  }
  now += 100;
  auto tail = enc.flush_all();
  consume(tail);
  r.delivered = got.completed().size();
  return r;
}

double pct(const SimResult& r) {
  return r.sent ? 100.0 * static_cast<double>(r.delivered) /
                      static_cast<double>(r.sent)
                : 0.0;
}

// Mixed per-layer geometry: stream 0 is the bench's critical-NAL config
// (sym 164/bpb 4), stream 1 uses the "global" 1312-symbol config at
// bpb 1 — the matrix burst_sim.cpp sweeps as "mixed-164/1312".
std::array<UepLayerCfg, 2> mixed_layers() {
  std::array<UepLayerCfg, 2> layers{};
  const int sym[2] = {164, 1312};
  const int bpb[2] = {4, 1};
  for (int s = 0; s < 2; ++s) {
    layers[static_cast<size_t>(s)].fec = SwConfig{sym[s], 64, 0.5};
    layers[static_cast<size_t>(s)].blocks_per_body = bpb[s];
  }
  return layers;
}

// Per-layer sent/delivered counters, plus a running index of the next body
// (across all layers) so a caller can drop a fixed, deterministic run of
// consecutive bodies mid-stream.
struct MixedResult {
  uint64_t sent[2] = {0, 0};
  uint64_t delivered[2] = {0, 0};
};

// Feeds n_pkts round-robined across both layers through the real
// UepEncoder -> (optional drop window) -> UepDecoder pipeline, following the
// same feed/poll/flush/drain cadence as run_sim(). drop_start/drop_count
// name a single deterministic window of consecutive *bodies* (not packets)
// to withhold from the decoder, mid-run; pass drop_count == 0 for the
// loss-free case.
MixedResult run_mixed_sim(int n_pkts, uint64_t drop_start, uint64_t drop_count) {
  auto layers = mixed_layers();
  UepEncoder enc(layers, /*flush_ms=*/15);
  UepDecoder dec(layers);

  MixedResult r;
  uint64_t body_idx = 0;
  mtest::FragCollector got;
  auto consume = [&](std::vector<UepBody>& bodies, uint64_t now) {
    for (auto& b : bodies) {
      uint64_t idx = body_idx++;
      if (drop_count > 0 && idx >= drop_start && idx < drop_start + drop_count)
        continue;
      for (auto& d : dec.add_body(b.body.data(), b.body.size(), now)) got.add(d);
    }
  };

  std::mt19937 rng(42);
  uint64_t now = 1000;
  for (int i = 0; i < n_pkts; ++i) {
    int stream = i % 2;
    auto unit = make_unit(stream, static_cast<uint32_t>(i), 9000, rng);
    ++r.sent[stream];
    auto bodies = enc.add_frame(stream, unit.data(), unit.size(), now);
    consume(bodies, now);
    if (i % 30 == 29) {
      now += 15;
      auto flushed = enc.poll(now);
      consume(flushed, now);
    }
  }
  now += 100;
  auto tail = enc.flush_all();
  consume(tail, now);
  for (auto& [sid, unit] : got.completed()) ++r.delivered[sid];
  return r;
}

// Every SW envelope of one body, in wire order — a thin wrapper over
// sbi_unpack so the frame-declaration tests below can walk a frame's
// bodies and classify each envelope as a source or a frame-end repair.
std::vector<sw::SwHeader> headers_of(const UepBody& b, int block_payload) {
  std::vector<sw::SwHeader> out;
  for (auto& env : sbi_unpack(b.body.data(), b.body.size(), block_payload).survivors) {
    sw::SwHeader h;
    if (sw::parse_header(env.data(), env.size(), &h)) out.push_back(h);
  }
  return out;
}

// Shared shape check for a 150-source-symbol enh frame (layers_for(164, 4,
// 128), past its 128-symbol window): it goes out as two parts of 75 sources,
// each followed by its own 38 repairs, which cover that part and nothing else.
void expect_two_parts(const std::vector<UepBody>& bodies, int block_payload) {
  std::vector<sw::SwHeader> flat;
  for (auto& b : bodies) {
    auto hs = headers_of(b, block_payload);
    flat.insert(flat.end(), hs.begin(), hs.end());
  }
  REQUIRE(flat.size() == 2 * (75 + 38));
  for (size_t part = 0; part < 2; ++part) {
    const size_t at = part * (75 + 38);
    const uint32_t first = flat[at].seq;
    for (size_t i = 0; i < 75; ++i) CHECK(!flat[at + i].repair && flat[at + i].seq == first + i);
    for (size_t i = 75; i < 75 + 38; ++i) {
      CHECK(flat[at + i].repair);
      CHECK(flat[at + i].window_len == 75);
      CHECK(flat[at + i].seq == first);
    }
  }
}

}  // namespace

TEST(lossless_delivers_everything) {
  auto r = run_sim(video_layers(1, 0.5), 1000, 0.0, 1);
  CHECK(r.delivered == r.sent);
}

TEST(survives_random_frame_loss) {
  for (int blocks : {1, 2, 4}) {
    auto r = run_sim(video_layers(blocks, 0.5), 1000, 5.0, 1);
    CHECK(pct(r) >= 99.5);
  }
}

TEST(survives_heavier_random_loss) {
  auto r = run_sim(video_layers(1, 0.5), 1000, 10.0, 1);
  CHECK(pct(r) >= 99.0);
}

TEST(survives_burst_loss) {
  // 1% loss events x 4-body bursts. A 30-packet frame has 15 repairs; only
  // the one-packet frames, gone whole in one burst, are beyond their own.
  auto r = run_sim(video_layers(1, 0.5), 1000, 1.0, 4);
  CHECK(pct(r) >= 99.0);
}

TEST(mixed_symbol_sizes_lossfree_delivery) {
  // 2000 frames round-robined across both layers of the mixed geometry
  // (sym 164/1312, bpb 4/1, window 64), zero loss -> every layer must
  // deliver exactly what it sent.
  auto r = run_mixed_sim(2000, /*drop_start=*/0, /*drop_count=*/0);
  for (int s = 0; s < 2; ++s) CHECK(r.delivered[s] == r.sent[s]);
}

TEST(mixed_symbol_sizes_burst_within_budget) {
  // Same traffic; drop 3 consecutive bodies once, mid-run. A frame survives
  // losing fewer symbols than it has repairs: layer 1 (7 sources, 4 repairs,
  // bpb 1) any 3 bodies, layer 0 (58 sources, 29 repairs, bpb 4) any 7.
  // Deterministic, fixed start index (not seeded random).
  auto r = run_mixed_sim(2000, /*drop_start=*/500, /*drop_count=*/3);
  for (int s = 0; s < 2; ++s) CHECK(r.delivered[s] == r.sent[s]);
}

// Single stream-1 pipeline (sym 1312 / bpb 1 / window 64) exposing the
// decoder so we can assert the loss-accounting invariant, not just delivery.
// Drops a fixed run of bodies starting at `drop_start`.
struct AcctResult {
  uint64_t sent = 0, delivered = 0;
  uint64_t syms_delivered = 0, syms_recovered = 0, syms_abandoned = 0;
};

AcctResult run_stream1_acct(int n_pkts, uint64_t drop_start, uint64_t drop_count) {
  auto layers = mixed_layers();
  UepEncoder enc(layers, /*flush_ms=*/15);
  UepDecoder dec(layers);

  AcctResult r;
  uint64_t body_idx = 0;
  uint64_t now = 1000;
  mtest::FragCollector got;
  auto consume = [&](std::vector<UepBody>& bodies) {
    for (auto& b : bodies) {
      uint64_t idx = body_idx++;
      if (drop_count > 0 && idx >= drop_start && idx < drop_start + drop_count)
        continue;
      for (auto& d : dec.add_body(b.body.data(), b.body.size(), now)) got.add(d);
    }
  };

  std::mt19937 rng(3);
  for (int i = 0; i < n_pkts; ++i) {
    auto unit = make_unit(1, static_cast<uint32_t>(i), 9000, rng);  // all stream 1
    ++r.sent;
    auto bodies = enc.add_frame(1, unit.data(), unit.size(), now);
    consume(bodies);
    if (i % 30 == 29) { now += 15; auto f = enc.poll(now); consume(f); }
  }
  now += 100;
  auto tail = enc.flush_all();
  consume(tail);

  for (auto& [sid, unit] : got.completed())
    if (sid == 1) ++r.delivered;
  auto st = dec.stats(1);
  r.syms_delivered = st.syms_delivered;
  r.syms_recovered = st.syms_recovered;
  r.syms_abandoned = st.syms_abandoned;
  return r;
}

// Each run_stream1_acct frame is 11 bodies: 7 sources, then its 4 repairs.

// The decoder admits symbols from before the first source it heard, so the
// frame's own repairs still restore the two sources lost ahead of it.
TEST(opening_losses_within_the_first_frames_repairs_are_recovered) {
  auto r = run_stream1_acct(400, /*drop_start=*/0, /*drop_count=*/2);
  CHECK(r.sent - r.delivered == 0);
  CHECK(r.syms_recovered == 2);
}

// The limit of the loss accounting: symbols before the first source heard are
// not counted. Five lost sources are more than four repairs restore, so the
// first frame is gone while syms_abandoned stays 0; every later frame arrives.
TEST(losses_before_the_first_source_heard_are_not_counted) {
  auto r = run_stream1_acct(400, /*drop_start=*/0, /*drop_count=*/5);
  CHECK(r.sent - r.delivered == 1);
  CHECK(r.syms_abandoned == 0);
}

// Once the stream runs, every unrecovered source is counted. The hole takes
// one frame's last 2 sources with all its repairs, and 5 sources of the next.
TEST(losses_in_a_running_stream_are_counted) {
  auto r = run_stream1_acct(400, /*drop_start=*/500, /*drop_count=*/11);
  CHECK(r.sent - r.delivered == 2);
  CHECK(r.syms_abandoned == 7);
}

// UepEncoder declares every frame (begin_frame/frame_hold_syms), so the
// frame's sources always close their body before the frame-end repairs
// ship in one of their own: one lost body cannot take a frame's tail
// sources together with the repairs that protect them.
TEST(small_frame_end_repairs_cover_the_whole_frame_in_their_own_body) {
  auto layers = layers_for(164, 4, 64);
  UepEncoder enc(layers, 15);
  std::mt19937 rng(42);
  auto unit = make_unit(/*stream=*/1, 0, 30 * 156 - 8, rng);  // 30 symbols exactly
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1000);
  const int bp = static_cast<int>(sw::kSwHeaderLen) + 164;

  size_t n_src = 0, n_rep = 0;
  bool seen_repair = false;
  uint32_t last_src_seq = 0;
  std::vector<size_t> repair_body_sizes;
  for (auto& b : bodies) {
    auto hs = headers_of(b, bp);
    REQUIRE(!hs.empty());
    const bool is_repair = hs.front().repair;
    for (auto& h : hs) CHECK(h.repair == is_repair);  // no body mixes kinds
    if (is_repair) {
      seen_repair = true;
      repair_body_sizes.push_back(hs.size());
      for (auto& h : hs) {
        CHECK(h.window_len == 30);
        CHECK(h.seq + h.window_len == last_src_seq + 1);
        ++n_rep;
      }
    } else {
      CHECK(!seen_repair);  // every source body precedes every repair body
      for (auto& h : hs) { last_src_seq = h.seq; ++n_src; }
    }
  }
  CHECK(n_src == 30);
  CHECK(n_rep == 15);  // ceil(30 * 0.5), all held: nothing spent mid-frame
  REQUIRE(repair_body_sizes.size() == 2);
  CHECK(repair_body_sizes[0] == 8);
  CHECK(repair_body_sizes[1] == 7);
}

TEST(big_frame_goes_out_as_parts_with_their_own_repairs) {
  auto layers = layers_for(164, 4, 128);
  UepEncoder enc(layers, 15);
  std::mt19937 rng(42);
  auto unit = make_unit(/*stream=*/1, 0, 150 * 156 - 8, rng);  // 150 symbols exactly
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1000);
  const int bp = static_cast<int>(sw::kSwHeaderLen) + 164;
  expect_two_parts(bodies, bp);
}

// A frame inside the window holds every repair to its end and each repair
// covers exactly that frame, the next frame's too. A loss at the frame's HEAD
// is what this buys: the tail rule's end batch would not reach it.
TEST(frame_inside_the_cap_is_covered_whole_by_its_end_batch) {
  auto layers = layers_for(164, 4, 128);
  UepEncoder enc(layers, 15);
  UepDecoder dec(layers);
  std::mt19937 rng(42);
  const int bp = static_cast<int>(sw::kSwHeaderLen) + 164;

  auto unit = make_unit(/*stream=*/1, 0, 90 * 156 - 8, rng);  // 90 symbols exactly
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1000);
  size_t n_rep = 0;
  bool seen_repair = false;
  for (auto& b : bodies) {
    auto hs = headers_of(b, bp);
    REQUIRE(!hs.empty());
    if (hs.front().repair) {
      seen_repair = true;
      for (auto& h : hs) { CHECK(h.window_len == 90); ++n_rep; }
    } else {
      CHECK(!seen_repair);  // nothing spent mid-frame
    }
  }
  CHECK(n_rep == 45);  // ceil(90 * 0.5)

  mtest::FragCollector got;
  for (size_t i = 1; i < bodies.size(); ++i)  // the first source body is lost
    for (auto& d : dec.add_body(bodies[i].body.data(), bodies[i].body.size(), 1000))
      got.add(d);
  CHECK(got.completed().size() == 1);

  auto unit2 = make_unit(/*stream=*/1, 1, 90 * 156 - 8, rng);
  auto bodies2 = enc.add_frame(1, unit2.data(), unit2.size(), 2000);
  auto last = headers_of(bodies2.back(), bp);
  REQUIRE(!last.empty());
  for (auto& h : last) { CHECK(h.repair); CHECK(h.window_len == 90); }
}


TEST(shed_frame_leaves_no_frame_state) {
  auto layers = layers_for(164, 4, 128);
  UepEncoder enc(layers, 15);
  std::mt19937 rng(42);
  enc.set_shed(1, true);
  auto shed_unit = make_unit(/*stream=*/1, 0, 30 * 156 - 8, rng);
  CHECK(enc.add_frame(1, shed_unit.data(), shed_unit.size(), 1000).empty());
  enc.set_shed(1, false);

  auto unit = make_unit(/*stream=*/1, 1, 150 * 156 - 8, rng);
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1000);
  const int bp = static_cast<int>(sw::kSwHeaderLen) + 164;
  expect_two_parts(bodies, bp);
}

// The whole point of a frame-end batch in its own body: losing the body
// carrying a frame's LAST sources must not lose the frame, because its
// repairs ship in a body of their own, never bundled with those sources.
TEST(late_loss_recovered_by_the_frame_end_batch) {
  auto layers = layers_for(164, 4, 64);
  UepEncoder enc(layers, 15);
  UepDecoder dec(layers);
  std::mt19937 rng(42);
  auto unit = make_unit(/*stream=*/1, 0, 30 * 156 - 8, rng);  // 30 symbols exactly
  auto bodies = enc.add_frame(1, unit.data(), unit.size(), 1000);
  const int bp = static_cast<int>(sw::kSwHeaderLen) + 164;

  // The last body whose envelopes are sources carries the frame's last
  // source(s).
  size_t drop_idx = bodies.size();
  for (size_t i = 0; i < bodies.size(); ++i) {
    auto hs = headers_of(bodies[i], bp);
    REQUIRE(!hs.empty());
    if (!hs.front().repair) drop_idx = i;
  }
  REQUIRE(drop_idx < bodies.size());

  mtest::FragCollector got;
  for (size_t i = 0; i < bodies.size(); ++i) {
    if (i == drop_idx) continue;  // one whole body dropped
    for (auto& d : dec.add_body(bodies[i].body.data(), bodies[i].body.size(), 1000))
      got.add(d);
  }
  CHECK(got.completed().size() == 1);
}


MTEST_MAIN
