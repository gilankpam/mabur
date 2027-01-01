#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace mabur {

// Per-frame virtual air-serialization clock.
//
// free_at_us_ is the moment the air becomes free given every body pushed to
// the TxQueue so far, priced at the applied op's PHY rate per layer:
//
//     air_us(body) = bytes * 8 / (rate_mbps * efficiency) + body_us
//     free_at      = max(free_at, now) + air_us(body)
//     backlog      = max(0, free_at - now)
//
// The max() clamp makes the model leaky: once the air catches up the
// backlog is 0 and any accumulated pricing error is gone (same floor the
// GS-side airdrain.py replay uses). Booked from ACTUAL emitted body bytes
// (header and fragment framing and repair quantization included), never from
// len*(1+ov) -- docs/airtime-model.md §1 measured a ~2x gain error in the
// naive formula. `efficiency` and `body_us` are calibration knobs
// (config air_clock.*): nominal PHY rate ignores preamble/SIFS, the
// half-duplex RCF/telemetry slots, aggregation and USB pacing.
//
// The backlog is bounded by what the TxQueue can hold (queue_bodies, 0 = no
// bound): the queue drops its oldest body when full and never tells the
// clock, so a dropped body stays booked. Without the bound a long overload
// books hours of air that never happen, and with the backlog above
// air_clock.shed_ms the enh layer stays shed long after the air is free.
//
// No clock of its own: every call takes the caller's steady-clock µs, like
// RcAgent's now_ms contract, so tests drive it synthetically.
//
// Thread-safe (fec-nack): the hot thread prices it
// (set_rates on an op change), books every video/probe body and reads the
// backlog per frame; the RX thread's T_NACK handler books every retransmit
// body. All three members take m_. The lock is per BODY (book) or per frame
// (backlog_us, set_rates), never per symbol, and the RX side holds it for a
// few arithmetic ops, so the hot thread's contention is negligible.
class AirClock {
 public:
  static constexpr int kProbeSid = 2;   // sid 0 = base, 1 = enh, 2 = probe body

  explicit AirClock(size_t queue_bodies = 0) : queue_bodies_(queue_bodies) {}

  void set_rates(double base_mbps, double enh_mbps, double probe_mbps,
                 uint32_t body_us) {
    std::lock_guard<std::mutex> l(m_);
    us_per_byte_[0] = per_byte(base_mbps);
    us_per_byte_[1] = per_byte(enh_mbps);
    us_per_byte_[2] = per_byte(probe_mbps);
    body_us_ = body_us;
  }

  // Books one pushed body. A sid with no rate (probe stream off, or an
  // out-of-range sid) books nothing: better an unbooked body than a body
  // priced at a rate the op never commanded.
  void book(uint64_t now_us, size_t bytes, int sid) {
    std::lock_guard<std::mutex> l(m_);
    if (sid < 0 || sid > kProbeSid) return;
    const double upb = us_per_byte_[sid];
    if (upb <= 0.0) return;
    const uint64_t start = free_at_us_ > now_us ? free_at_us_ : now_us;
    const double cost = static_cast<double>(bytes) * upb +
                        static_cast<double>(body_us_);
    free_at_us_ = start + static_cast<uint64_t>(cost + 0.5);
    largest_body_ = std::max(largest_body_, bytes);
    if (queue_bodies_ > 0) {
      // Priced at the slower of this body's and the base layer's rate, so a
      // small probe body flying a rung up cannot pull the bound in.
      const double body_cost =
          static_cast<double>(largest_body_) * std::max(upb, us_per_byte_[0]) +
          static_cast<double>(body_us_);
      const double full_us = static_cast<double>(queue_bodies_) * body_cost;
      free_at_us_ = std::min(free_at_us_, now_us + static_cast<uint64_t>(full_us + 0.5));
    }
  }

  uint32_t backlog_us(uint64_t now_us) const {
    std::lock_guard<std::mutex> l(m_);
    if (free_at_us_ <= now_us) return 0;
    const uint64_t d = free_at_us_ - now_us;
    return d > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(d);
  }

 private:
  static double per_byte(double mbps) { return mbps > 0.0 ? 8.0 / mbps : 0.0; }
  double us_per_byte_[3] = {0.0, 0.0, 0.0};
  uint32_t body_us_ = 0;
  uint64_t free_at_us_ = 0;
  const size_t queue_bodies_;
  size_t largest_body_ = 0;
  mutable std::mutex m_;   // guards every member above
};

}  // namespace mabur
