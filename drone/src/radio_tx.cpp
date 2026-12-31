#include "radio_tx.h"

#include <cstring>

#include "RadiotapBuilder.h"
#include "TxMode.h"
#include "mabur/sw_wire.h"

namespace mabur {

namespace {

// Canonical SA: the mabur SA both ends filter on. Historically devourer's
// probe-req canonical SA; still used in QoS-Data (A-MPDU wire) and the GS's
// uplink 0x40 control frames.
constexpr uint8_t kCanonicalSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
constexpr size_t kDot11HeaderLen = 26;  // QoS-Data: 24 + 2-byte QoS control

devourer::TxMode to_tx_mode(const rc::LayerTxSpec& s, uint8_t bw) {
  devourer::TxMode m;
  if (s.mode == rc::PhyMode::VHT) {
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

// Writes the 26-byte 802.11 QoS-Data header (frame control | duration | DA |
// SA | BSSID | seq_ctl | QoS ctl) at `out`. QoS-Data (not the old probe-req)
// because the MAC's A-MPDU engine aggregates ONLY QoS-Data on a data queue
// (docs/findings/2026-08-31-dq-spike.md §11); the wire is QoS-Data
// unconditionally — aggregation on/off never changes the frame layout. QoS
// ctl = TID 0, ack-policy No-Ack (no BlockAck peer exists; FEC covers loss).
// seq_ctl carries `seq` in the sequence-number subfield (fragment 0) at the
// same bytes 22-23 as the old layout — the GS gap detector reads it
// unchanged.
void write_dot11_header(uint8_t* out, uint16_t seq) {
  out[0] = 0x88;
  out[1] = 0x00;
  out[2] = 0x00;
  out[3] = 0x00;
  std::memset(out + 4, 0xff, 6);
  std::memcpy(out + 10, kCanonicalSa, 6);
  std::memcpy(out + 16, kCanonicalSa, 6);
  uint16_t seq_ctl = static_cast<uint16_t>(seq << 4);
  out[22] = static_cast<uint8_t>(seq_ctl & 0xff);
  out[23] = static_cast<uint8_t>((seq_ctl >> 8) & 0xff);
  out[24] = 0x20;  // QoS ctl low: TID 0, ack-policy [6:5] = 01 (No Ack)
  out[25] = 0x00;  // QoS ctl high
}

}  // namespace

RadioTx::RadioTx(FrameSink& sink) : sink_(sink) {}

std::shared_ptr<RadioTx::Cache> RadioTx::load_cache() {
  std::lock_guard<std::mutex> l(cache_mu_);
  return cache_;
}

void RadioTx::set_ladder(const std::array<rc::LayerTxSpec, 2>& ladder,
                         const std::optional<rc::LayerTxSpec>& probe) {
  auto next = std::make_shared<Cache>();
  for (size_t i = 0; i < ladder.size(); ++i)
    next->layers[i].radiotap =
        devourer::build_stream_radiotap(to_tx_mode(ladder[i], ladder[i].bw));
  {
    devourer::TxMode rm = to_tx_mode(ladder[0], ladder[0].bw);
    rm.no_agg = true;
    // NORMAL, not HIGH: the chip backs off before every HIGH frame, and the
    // GS's next request starts in such a pause and is hit by the next
    // re-send. A NORMAL burst leaves back to back.
    rm.queue = devourer::TxQueue::Normal;
    next->layers[3].radiotap = devourer::build_stream_radiotap(rm);
  }
  if (probe) {
    // The probe airs alone (no_agg): folded into the current rung's
    // aggregate it would fly at the current rung's rate/width and its
    // clean streak would prove nothing (see control_tx_mode.h).
    devourer::TxMode pm = to_tx_mode(*probe, probe->bw);
    pm.no_agg = true;
    next->layers[2].radiotap = devourer::build_stream_radiotap(pm);
  }
  // Single swap: the whole radiotap table changes together, so
  // send_body() (hot thread) can never observe a torn mix of old and new
  // layer entries.
  std::lock_guard<std::mutex> l(cache_mu_);
  cache_.swap(next);
}

bool RadioTx::build_frame(const Cache& cache, uint8_t stream_id,
                          const uint8_t* body, size_t len,
                          std::vector<uint8_t>& out) {
  size_t idx = stream_id == kProbeStreamId ? 2
               : (stream_id & kRetxMark) ? 3
               : (stream_id >= 2 ? 0 : stream_id);
  const LayerCache& lc = cache.layers[idx];

  // Missing radiotap cache entry (e.g. called before set_ladder). Sequence
  // is consumed regardless to let a ground-station gap detector see the drop.
  if (lc.radiotap.empty()) {
    seq_ = static_cast<uint16_t>((seq_ + 1) & 0xFFF);
    ++drops_;
    return false;
  }

  const std::vector<uint8_t>& radiotap = lc.radiotap;

  size_t rl = radiotap.size();
  size_t frame_len = rl + kDot11HeaderLen + len;
  if (out.size() < frame_len) out.resize(frame_len);

  std::memcpy(out.data(), radiotap.data(), rl);
  write_dot11_header(out.data() + rl, seq_);
  if (len > 0) std::memcpy(out.data() + rl + kDot11HeaderLen, body, len);
  out.resize(frame_len);

  // Sequence is consumed regardless of the eventual send() outcome, so a
  // ground-station gap detector observes any drop as a skipped seq number.
  seq_ = static_cast<uint16_t>((seq_ + 1) & 0xFFF);
  return true;
}

bool RadioTx::send_body(uint8_t stream_id, const uint8_t* body, size_t len) {
  auto cache = load_cache();
  if (!build_frame(*cache, stream_id, body, len, scratch_)) return false;

  bool ok = sink_.send(scratch_.data(), scratch_.size());
  if (ok) {
    ++sent_;
  } else {
    ++drops_;
  }
  return ok;
}

size_t RadioTx::send_bodies(const std::vector<UepBody>& bodies) {
  if (bodies.empty()) return 0;
  auto cache = load_cache();
  if (pool_.size() < bodies.size()) pool_.resize(bodies.size());

  std::vector<FrameSink::View> views;
  views.reserve(bodies.size());
  size_t built = 0;
  for (const auto& b : bodies) {
    if (!build_frame(*cache, b.stream_id, b.body.data(), b.body.size(),
                     pool_[built]))
      continue;  // drop already counted; seq consumed
    views.push_back(FrameSink::View{pool_[built].data(), pool_[built].size()});
    ++built;
  }
  if (views.empty()) return 0;

  size_t ok = sink_.send_many(views.data(), views.size());
  sent_ += ok;
  drops_ += views.size() - ok;
  return ok;
}

}  // namespace mabur
