#include <algorithm>
#include <cstdint>
#include <cstring>
#include <optional>
#include <vector>

#include "mtest.h"
#include "mabur/profile.h"
#include "radio_tx.h"

#include "RadiotapBuilder.h"
#include "RadiotapTxFlags.h"
#include "TxMode.h"
#include "control_tx_mode.h"

using namespace mabur;
using namespace mabur::rc;

namespace {

// Canonical SA devourer's build_dot11_probe_req() uses (streamtx/main.cpp).
const uint8_t kCanonicalSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};

// Records every frame handed to send(); can be told to reject the next N
// frames to exercise the drop-counting path.
class CaptureSink : public FrameSink {
 public:
  bool send(const uint8_t* frame, size_t len) override {
    if (reject_next_ > 0) {
      --reject_next_;
      return false;
    }
    frames_.emplace_back(frame, frame + len);
    return true;
  }

  void reject_next(int n) { reject_next_ = n; }

  std::vector<std::vector<uint8_t>> frames_;
  int reject_next_ = 0;
};

devourer::TxMode to_tx_mode(const LayerTxSpec& s, uint8_t bw) {
  devourer::TxMode m;
  if (s.mode == PhyMode::VHT) {
    m.mode = devourer::TxMode::Mode::VHT;
    m.vht_mcs = s.mcs;
    m.vht_nss = 1;
  } else {
    m.mode = devourer::TxMode::Mode::HT;
    m.ht_mcs = s.mcs;
  }
  m.bw_mhz = bw;
  m.sgi = s.sgi;
  m.ldpc = s.ldpc;
  m.stbc = s.stbc;
  return m;
}

uint16_t read_le16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

}  // namespace

TEST(send_body_second_frame_has_ht_radiotap_and_dot11_header) {
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 2, 20);
  tx.set_ladder(ladder, std::nullopt);

  const uint8_t body0[] = {0xaa, 0xbb};
  const uint8_t body1[] = {0x01, 0x02, 0x03, 0x04};
  CHECK(tx.send_body(0, body0, sizeof(body0)));
  CHECK(tx.send_body(0, body1, sizeof(body1)));

  REQUIRE(sink.frames_.size() == 2);
  const auto& f = sink.frames_[1];  // seq 1

  REQUIRE(f.size() > 4);
  uint16_t rl = read_le16(&f[2]);
  CHECK(rl == 13);  // HT path radiotap length

  REQUIRE(f.size() >= static_cast<size_t>(rl) + 26 + sizeof(body1));
  const uint8_t* hdr = &f[rl];
  CHECK(hdr[0] == 0x88);  // QoS-Data
  CHECK(hdr[1] == 0x00);  // no To/FromDS
  CHECK(hdr[2] == 0x00);
  CHECK(hdr[3] == 0x00);
  for (int i = 0; i < 6; ++i) CHECK(hdr[4 + i] == 0xff);
  for (int i = 0; i < 6; ++i) CHECK(hdr[10 + i] == kCanonicalSa[i]);
  for (int i = 0; i < 6; ++i) CHECK(hdr[16 + i] == kCanonicalSa[i]);
  uint16_t seq_ctl = read_le16(&hdr[22]);
  CHECK(seq_ctl == (1 << 4));
  CHECK(hdr[24] == 0x20);  // QoS ctl: TID 0, ack-policy No-Ack
  CHECK(hdr[25] == 0x00);

  const uint8_t* body_out = &f[static_cast<size_t>(rl) + 26];
  CHECK(std::memcmp(body_out, body1, sizeof(body1)) == 0);

  CHECK(tx.sent() == 2);
  CHECK(tx.drops() == 0);
  CHECK(tx.seq() == 2);
}

TEST(seq_wraps_at_4096) {
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 0, 20);
  tx.set_ladder(ladder, std::nullopt);

  const uint8_t body[] = {0x00};
  for (int i = 0; i < 4096; ++i) {
    CHECK(tx.send_body(0, body, sizeof(body)));
  }
  CHECK(tx.seq() == 0);
}

TEST(vht_ladder_radiotap_length_is_22) {
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::VHT, 4, 80);
  tx.set_ladder(ladder, std::nullopt);

  const uint8_t body[] = {0xde, 0xad, 0xbe, 0xef};
  CHECK(tx.send_body(0, body, sizeof(body)));
  CHECK(tx.send_body(0, body, sizeof(body)));

  REQUIRE(sink.frames_.size() == 2);
  const auto& f = sink.frames_[1];
  uint16_t rl = read_le16(&f[2]);
  CHECK(rl == 22);  // VHT path radiotap length
}

TEST(sink_rejection_increments_drops_and_still_consumes_seq) {
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 0, 20);
  tx.set_ladder(ladder, std::nullopt);

  const uint8_t body[] = {0x7};
  sink.reject_next(1);
  CHECK(tx.send_body(0, body, sizeof(body)) == false);
  CHECK(tx.drops() == 1);
  CHECK(tx.sent() == 0);
  CHECK(tx.seq() == 1);  // seq still consumed despite drop

  CHECK(tx.send_body(0, body, sizeof(body)) == true);
  CHECK(tx.sent() == 1);
  CHECK(tx.drops() == 1);
  CHECK(tx.seq() == 2);
}

TEST(send_body_before_set_ladder_drops_and_consumes_seq) {
  CaptureSink sink;
  RadioTx tx(sink);
  // Intentionally do NOT call set_ladder() so radiotap cache is empty.

  const uint8_t body[] = {0xaa, 0xbb};
  CHECK(tx.send_body(0, body, sizeof(body)) == false);

  CHECK(sink.frames_.size() == 0);  // No frame was sent to sink
  CHECK(tx.drops() == 1);
  CHECK(tx.sent() == 0);
  CHECK(tx.seq() == 1);  // Sequence was still consumed
}

namespace {
// Records send_many batch sizes; accepts everything.
class BatchSink : public FrameSink {
 public:
  bool send(const uint8_t* frame, size_t len) override {
    frames_.emplace_back(frame, frame + len);
    return true;
  }
  size_t send_many(const View* v, size_t n) override {
    batches_.push_back(n);
    for (size_t i = 0; i < n; ++i) frames_.emplace_back(v[i].data, v[i].data + v[i].len);
    return n;
  }
  std::vector<std::vector<uint8_t>> frames_;
  std::vector<size_t> batches_;
};
}  // namespace

TEST(send_bodies_matches_send_body_framing) {
  // Batch and per-body paths must produce byte-identical frames and the
  // same seq/sent accounting (CaptureSink exercises the default send_many
  // per-frame fallback).
  CaptureSink a_sink;
  CaptureSink b_sink;
  RadioTx a(a_sink);
  RadioTx b(b_sink);
  auto ladder = ladder_from(PhyMode::HT, 2, 20);
  a.set_ladder(ladder, std::nullopt);
  b.set_ladder(ladder, std::nullopt);

  std::vector<UepBody> bodies;
  for (uint8_t i = 0; i < 7; ++i)
    bodies.push_back(UepBody{static_cast<uint8_t>(i % 4),
                             std::vector<uint8_t>(40 + i, static_cast<uint8_t>(i))});

  for (auto& bd : bodies) a.send_body(bd.stream_id, bd.body.data(), bd.body.size());
  CHECK(b.send_bodies(bodies) == bodies.size());

  REQUIRE(a_sink.frames_.size() == b_sink.frames_.size());
  for (size_t i = 0; i < a_sink.frames_.size(); ++i)
    CHECK(a_sink.frames_[i] == b_sink.frames_[i]);
  CHECK(a.seq() == b.seq());
  CHECK(a.sent() == b.sent());
  CHECK(b.drops() == 0);
}

TEST(send_bodies_submits_one_batch) {
  BatchSink sink;
  RadioTx tx(sink);
  tx.set_ladder(ladder_from(PhyMode::HT, 2, 20), std::nullopt);
  std::vector<UepBody> bodies;
  for (int i = 0; i < 5; ++i) bodies.push_back(UepBody{1, std::vector<uint8_t>(32, 0x5A)});
  CHECK(tx.send_bodies(bodies) == 5);
  REQUIRE(sink.batches_.size() == 1);
  CHECK(sink.batches_[0] == 5);
  CHECK(tx.sent() == 5);
}

TEST(send_body_maps_msp_to_base_slot) {
  // MSP OSD (stream_id=4) should ride the base rate (slot 0, mcs-1).
  // Set up a ladder with base mcs4, enh mcs5, verify stream_id 4 uses slot 0.
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 5, 20);  // base mcs4, enh mcs5
  tx.set_ladder(ladder, std::nullopt);

  const uint8_t body[] = {0xaa, 0xbb};
  CHECK(tx.send_body(4, body, sizeof(body)));  // MSP stream_id

  REQUIRE(sink.frames_.size() == 1);
  const auto& f = sink.frames_[0];

  // Extract radiotap length to find where the frame body starts
  REQUIRE(f.size() > 4);
  uint16_t rl = read_le16(&f[2]);
  REQUIRE(f.size() >= static_cast<size_t>(rl) + 26 + sizeof(body));

  // Build the expected radiotap from the base slot (slot 0)
  const auto expected_radiotap = devourer::build_stream_radiotap(
      to_tx_mode(ladder[0], ladder[0].bw));

  // Verify the radiotap in the captured frame matches the base slot
  REQUIRE(rl == expected_radiotap.size());
  for (size_t i = 0; i < expected_radiotap.size(); ++i) {
    CHECK(f[i] == expected_radiotap[i]);
  }

  CHECK(tx.sent() == 1);
  CHECK(tx.drops() == 0);
}

TEST(probe_stream_rides_third_slot) {
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 4, 20);
  LayerTxSpec probe = ladder[1];
  probe.mcs = 6;
  tx.set_ladder(ladder, probe);
  const uint8_t body[] = {0x01, 0x02};
  CHECK(tx.send_body(5, body, sizeof(body)));
  REQUIRE(sink.frames_.size() == 1);
  const auto& f = sink.frames_[0];
  const uint16_t rl = read_le16(&f[2]);
  devourer::TxMode want_mode = to_tx_mode(probe, probe.bw);
  want_mode.no_agg = true;  // the probe layer always airs alone
  const auto want = devourer::build_stream_radiotap(want_mode);
  REQUIRE(rl == want.size());
  CHECK(std::equal(want.begin(), want.end(), f.begin()));
  CHECK(f[12] == 6);  // HT radiotap MCS byte
}

TEST(probe_stream_dropped_when_no_probe_slot) {
  CaptureSink sink;
  RadioTx tx(sink);
  tx.set_ladder(ladder_from(PhyMode::HT, 4, 20), std::nullopt);
  const uint8_t body[] = {0x01};
  CHECK(!tx.send_body(5, body, sizeof(body)));
  CHECK(sink.frames_.empty());
  CHECK(tx.drops() == 1);
  CHECK(tx.seq() == 1);  // seq consumed like every other drop
}

// HT radiotap layout (devourer RadiotapBuilder.cpp): 8-byte header, then
// TX_FLAGS u16 LE at offset 8, then the 3-byte MCS field. no_agg is the
// devourer-private TX_FLAGS bit kRadiotapTxFlagNoAgg.
static bool radiotap_no_agg(const std::vector<uint8_t>& frame) {
  REQUIRE(frame.size() >= 13);
  return (read_le16(frame.data() + 8) & devourer::kRadiotapTxFlagNoAgg) != 0;
}

TEST(probe_frames_are_no_agg_and_video_frames_are_not) {
  // With A-MPDU on, the chip folds co-queued frames into one PPDU at ONE
  // rate/width (docs/findings/2026-09-23-bw40-sweep.md "Aggregation"): a
  // probe at the next rung pulled into the current rung's aggregate
  // measures nothing. The probe layer therefore airs alone.
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 4, 20);
  auto probe = ladder_from(PhyMode::HT, 3, 40)[1];
  tx.set_ladder(ladder, probe);
  const uint8_t body[] = {0x01};
  CHECK(tx.send_body(0, body, 1));
  CHECK(tx.send_body(1, body, 1));
  CHECK(tx.send_body(kProbeStreamId, body, 1));
  REQUIRE(sink.frames_.size() == 3);
  CHECK(!radiotap_no_agg(sink.frames_[0]));
  CHECK(!radiotap_no_agg(sink.frames_[1]));
  CHECK(radiotap_no_agg(sink.frames_[2]));
}

// The devourer-private TX_FLAGS queue field (TxMode::queue), same offset.
static devourer::TxQueue radiotap_queue(const std::vector<uint8_t>& frame) {
  REQUIRE(frame.size() >= 13);
  return devourer::radiotap_tx_queue(read_le16(frame.data() + 8));
}

TEST(nack_resends_ride_the_normal_queue_alone_at_the_base_rate) {
  // A re-send must pass the video already waiting in the chip's LOW queue,
  // so it goes on NORMAL (which also takes it out of the aggregate). Video
  // and every other stream keep the chip's own choice.
  CaptureSink sink;
  RadioTx tx(sink);
  auto ladder = ladder_from(PhyMode::HT, 4, 40);
  ladder[1].mcs = 5;
  tx.set_ladder(ladder, std::nullopt);
  const uint8_t body[] = {0x01};
  CHECK(tx.send_body(kRetxMark, body, 1));
  CHECK(tx.send_body(0, body, 1));
  CHECK(tx.send_body(1, body, 1));
  CHECK(tx.send_body(kMspStreamId, body, 1));
  REQUIRE(sink.frames_.size() == 4);
  devourer::TxMode want_mode = to_tx_mode(ladder[0], ladder[0].bw);
  want_mode.no_agg = true;
  want_mode.queue = devourer::TxQueue::Normal;
  const auto want = devourer::build_stream_radiotap(want_mode);
  const auto& f = sink.frames_[0];
  REQUIRE(read_le16(&f[2]) == want.size());
  CHECK(std::equal(want.begin(), want.end(), f.begin()));
  CHECK(f[12] == 4);  // the base layer's MCS, not the enhancement's
  CHECK(radiotap_queue(f) == devourer::TxQueue::Normal);
  for (size_t i = 1; i < 4; ++i) {
    CHECK(radiotap_queue(sink.frames_[i]) == devourer::TxQueue::Auto);
    CHECK(!radiotap_no_agg(sink.frames_[i]));
  }
}

TEST(control_frames_keep_the_chips_own_queue) {
  // Management-type, so the chip puts them on HIGH: single frames, ahead of
  // re-sends (NORMAL) and video (LOW).
  for (const bool ldpc : {true, false}) {
    const devourer::TxMode m = control_tx_mode(ldpc);
    CHECK(m.queue == devourer::TxQueue::Auto);
    CHECK(radiotap_queue(devourer::build_stream_radiotap(m)) ==
          devourer::TxQueue::Auto);
  }
}

TEST(control_tx_mode_is_mcs0_20mhz_coded_and_no_agg) {
  const devourer::TxMode m = control_tx_mode();
  CHECK(m.mode == devourer::TxMode::Mode::HT);
  CHECK(m.ht_mcs == 0);
  CHECK(m.bw_mhz == 20);
  CHECK(m.ldpc && m.stbc && !m.sgi);
  CHECK(m.no_agg);
  const auto rt = devourer::build_stream_radiotap(m);
  CHECK(radiotap_no_agg(rt));
}

TEST(control_tx_mode_ldpc_off_keeps_the_rest) {
  const devourer::TxMode m = control_tx_mode(/*ldpc=*/false);
  CHECK(!m.ldpc);
  CHECK(m.stbc && !m.sgi && m.no_agg);
  CHECK(m.ht_mcs == 0 && m.bw_mhz == 20);
}

MTEST_MAIN
