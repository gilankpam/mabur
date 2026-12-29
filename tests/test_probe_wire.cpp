#include "mtest.h"
#include "mabur/probe_wire.h"
#include "mabur/sw_wire.h"
#include "mabur/uep_encoder.h"
using namespace mabur;
using namespace mabur::probe;

static constexpr int kPayload = kVideoSymbolSize;

TEST(probe_body_is_a_full_video_packet_long) {
  ProbeHdr h{0x01020304, 0x05, 0x0607};
  auto b = build_probe_body(h, kPayload);
  CHECK(b.size() == 1405);
  CHECK(b.size() == probe_body_len(kPayload));
  CHECK(sw::peek_sid(b.data(), b.size()) == kProbeStreamId);
}

TEST(probe_header_round_trips) {
  ProbeHdr h{42, 0x24, 999};
  auto b = build_probe_body(h, kPayload);
  ProbeHdr got;
  REQUIRE(parse_hdr(b.data() + sw::kSwHeaderLen, kPayload, &got));
  CHECK(got.seq == 42); CHECK(got.profile == 0x24); CHECK(got.enh_fid == 999);
  ProbeRx rx;
  REQUIRE(parse_probe_body(b.data(), b.size(), kPayload, &rx));
  CHECK(rx.n_blocks == 1); CHECK(rx.n_ok == 1); CHECK(rx.survivors == 1);
  CHECK(rx.hdr.seq == 42); CHECK(rx.hdr.profile == 0x24); CHECK(rx.hdr.enh_fid == 999);
  // A radio may hand the body over with bytes after it.
  b.insert(b.end(), {1, 2, 3, 4});
  CHECK(parse_probe_body(b.data(), b.size(), kPayload, &rx));
}

TEST(corrupt_body_is_unparseable) {
  auto b = build_probe_body(ProbeHdr{7, 0x03, 1}, kPayload);
  b[sw::kSwHeaderLen + 300] ^= 0x55;  // a fill byte
  ProbeRx rx;
  CHECK(!parse_probe_body(b.data(), b.size(), kPayload, &rx));
}

TEST(fill_is_deterministic_per_seq) {
  auto a = build_probe_body(ProbeHdr{9, 1, 1}, kPayload);
  auto b = build_probe_body(ProbeHdr{9, 1, 1}, kPayload);
  auto c = build_probe_body(ProbeHdr{10, 1, 1}, kPayload);
  CHECK(a == b); CHECK(a != c);
}

TEST(payload_size_mismatch_is_rejected) {
  // A drone and a GS that disagree on the payload size must read as "no
  // probes parse".
  auto b = build_probe_body(ProbeHdr{7, 0x03, 1}, 346);
  ProbeRx rx;
  CHECK(!parse_probe_body(b.data(), b.size(), 348, &rx));
}

TEST(short_or_wrong_stream_body_rejected) {
  ProbeRx rx;
  std::vector<uint8_t> junk(20, 0);
  CHECK(!parse_probe_body(junk.data(), junk.size(), kPayload, &rx));
  // A whole packet of another stream.
  auto b = build_probe_body(ProbeHdr{7, 0x03, 1}, kPayload);
  b[10] = 1;
  sw::seal(b.data(), b.size());
  CHECK(!parse_probe_body(b.data(), b.size(), kPayload, &rx));
}

MTEST_MAIN
