#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <vector>

#include "mabur/sw_encoder.h"  // SwConfig
#include "mabur/arrival_tracker.h"

namespace mabur {

// Per-envelope transition-boundary hint for loss attribution (FEC-generation
// attribution). kPre = the air frame carrying this envelope was heard at a
// pre-transition PHY rate (provably old-op, however late it arrived); kPost =
// heard at the expected post-transition rate; kNone = no boundary armed or
// rate unknown.
enum class SwBoundary : uint8_t { kNone = 0, kPre, kPost };

// One loss episode (fec.log gauge): a run of source seqs the
// channel never delivered directly, grouped with any other such run within
// one repair window of it (they compete for the same repairs). Final at
// horizon eviction, so `missing` counts only seqs whose direct copy never
// showed inside the horizon: repair-recovered-then-heard symbols are NOT
// missing (the repair merely won an arrival race). `repairs` is every
// distinct repair received whose window intersects [first_seq, first_seq +
// span) -- the parity the decoder had to work with, whether it needed it
// or not. The reader (tools/flightreport.py) turns missing/repairs and the
// applied overhead into "the overhead this episode would have needed".
struct LossEpisode {
  uint64_t first_seq = 0;  // virtual seq of the first missing source
  uint32_t span = 0;       // last missing - first missing + 1
  uint32_t missing = 0;    // recovered + retx + abandoned
  uint32_t recovered = 0;  // repaired, direct copy never heard
  uint32_t retx = 0;       // filled by a retransmit, direct copy never heard
  uint32_t abandoned = 0;  // fell off the horizon unknown
  uint32_t stale = 0;      // of missing, below the transition watermark
  uint32_t repairs = 0;    // distinct covering repairs received
  uint32_t window = 0;     // repair window as flown at close
};

// Streaming decoder for SwEncoder envelopes. Sources deliver IMMEDIATELY
// and register as known; repairs reduce against known symbols, then join an
// incremental Gaussian elimination over the missing seqs — a row down to one
// coefficient is a recovered symbol (delivered late, then substituted back,
// which can cascade). No in-order contract: symbols are self-contained
// (packets never span symbols) and FrameStream tolerates any fragment arrival
// order, so there is no reorder-and-wait stage before delivery.
//
// Wire u32 seqs are unwrapped to internal u64 ("virtual") seqs so std::map
// ordering survives wrap. A source seq jumping more than kResetSpan from the
// newest known seq means the encoder restarted (drone reboot) — the decoder
// resets state and re-anchors rather than dropping everything as stale.
//
// State floor: base_ = newest - horizon. Seqs falling below base_ while
// unknown count syms_abandoned (the layer's loss number); known payloads
// below base_ are evicted; rows referencing anything below base_ are
// unsolvable and dropped. expire_rows_older_than() is the wall-clock
// backstop for low-rate layers where seq barely advances; rows it drops are
// NOT counted abandoned (the horizon owns loss accounting).
class SwDecoder {
 public:
  explicit SwDecoder(const SwConfig& cfg, uint32_t seq_horizon = 0,
                     uint32_t arrival_guard = 0);

  // Feeds one received envelope; returns app packets unpacked from every
  // symbol that became known (source first, cascades after). Malformed or
  // config-mismatched envelopes are counted and dropped, never applied.
  // retx: the carrying body is a NACK retransmit (kRetxMark). It fixes
  // the video only: never touches the arrival
  // tracker, counts syms_retx (not delivered, not recovered), and a retx of
  // a seq already known changes nothing.
  std::vector<std::vector<uint8_t>> add_symbol(const uint8_t* env, size_t len,
                                               uint64_t now_ms,
                                               SwBoundary b = SwBoundary::kNone,
                                               bool retx = false);
  // Wire seq of the symbol each packet of the last add_symbol() came from,
  // parallel to its return vector (cascade-recovered packets carry their
  // own symbol's seq).
  const std::vector<uint32_t>& last_out_seqs() const { return last_out_seqs_; }

  // An owner that knows which symbols are still wanted names the oldest one:
  // the state floor then sits at that seq, not a fixed count behind the
  // newest (kMaxHeld bounds the memory). A symbol is kept, and a re-send of
  // it taken, for as long as the owner wants it, at any packet rate. Until
  // the first call, and again after an encoder restart, the floor is the
  // constructor's horizon.
  void hold_floor(uint32_t wire_seq);
  static constexpr uint64_t kMaxHeld = 8192;

  // Drops repair rows first seen more than deadline_ms ago. Call ~1 Hz.
  // Precondition: now_ms monotonic non-decreasing.
  int expire_rows_older_than(uint64_t deadline_ms, uint64_t now_ms);

  uint64_t syms_delivered() const { return syms_delivered_; }
  uint64_t syms_recovered() const { return syms_recovered_; }
  // Recovered symbols whose direct source copy later arrived anyway: the
  // repair merely won an arrival race, the channel did deliver the symbol.
  // Loss metrics must treat these as arrived — recovered alone reads a
  // reorder-heavy healthy link as lossy (2x-parity rung 0 measured 19-26%
  // phantom pre-FEC loss on a clean bench).
  uint64_t syms_recovered_arrived() const { return syms_recovered_arrived_; }
  uint64_t syms_abandoned() const { return syms_abandoned_; }
  // Symbols first made known by a retransmit body, and of those, how many
  // a direct (non-retx) copy later showed for (the channel delivered after
  // all -- same race as syms_recovered_arrived).
  uint64_t syms_retx() const { return syms_retx_; }
  uint64_t syms_retx_arrived() const { return syms_retx_arrived_; }
  // Symbol-space transition watermark (loss attribution). mark_transition()
  // snapshots the newest seq; while the boundary is open every abandonment
  // books stale, kPre envelopes advance the watermark, and the first kPost
  // SOURCE closes it at (its seq - 1). Owner (UepDecoder) drives hints and
  // force-closes on expiry. Vseqs are monotonic u64: no wrap, no decay —
  // seqs at or below the watermark book stale forever, which is exactly
  // right (they cannot recur).
  void mark_transition();
  void close_boundary() { wm_open_ = false; }
  bool boundary_open() const { return wm_open_; }
  uint64_t syms_abandoned_stale() const { return syms_abandoned_stale_; }
  // Drains the loss episodes closed since the last call (see LossEpisode).
  // An episode closes once eviction has passed its last seq by a full
  // repair window with nothing else joining it. An owner that never drains
  // (MspSink, bench tools) is bounded: past kMaxQueuedEpisodes the oldest
  // closed episode is dropped.
  static constexpr size_t kMaxQueuedEpisodes = 1024;
  std::vector<LossEpisode> take_episodes();
  // Arrival-time pre-FEC accounting (ArrivalTracker):
  // expected = seq advance past the settle line, arrived = heard; stale
  // twins follow the same watermark boundary abandonment uses.
  uint64_t arr_expected() const { return arr_.expected(); }
  uint64_t arr_arrived() const { return arr_.arrived(); }
  uint64_t arr_expected_stale() const { return arr_.expected_stale(); }
  uint64_t arr_arrived_stale() const { return arr_.arrived_stale(); }
  uint64_t arr_late() const { return arr_.late(); }
  // The ArrivalTracker guard this decoder was constructed with.
  // ArrivalTracker::kDefaultGuard if the constructor's arrival_guard arg was 0.
  uint32_t arrival_guard() const { return arr_guard_; }
  uint64_t symbols_in() const { return symbols_in_; }
  // Highest virtual seq seen or implied — its ADVANCE rate is the stream's
  // send rate (loss-robust; any arriving symbol moves it). 0 before the
  // first source anchors the seq space. Feeds GapTimeoutPolicy.
  uint64_t newest_seq() const { return have_seq_ ? newest_v_ : 0; }
  // Largest repair window_len observed — the TX sliding window as actually
  // flown. 0 until the first repair. Sizes the loss episodes.
  int repair_window() const { return repair_window_hwm_; }
  // Largest repair window_len seen in the last one to two seconds. The span
  // changes per frame, so one big frame must not stretch GapTimeoutPolicy's
  // wait for the rest of the session the way the high-water mark would. 0
  // until the first repair; holds its value while no repair arrives.
  int repair_window_recent() const { return std::max(rw_cur_, rw_prev_); }
  uint64_t symbols_dropped_bad_cfg() const { return symbols_dropped_bad_cfg_; }
  uint64_t symbols_dropped_stale() const { return symbols_dropped_stale_; }
  // Repairs that could solve nothing -- a second-card copy of one already
  // admitted, or one whose whole window is already known -- and were not
  // eliminated. On a clean link this is every repair.
  uint64_t repairs_skipped() const { return repairs_skipped_; }
  uint64_t packets_out() const { return packets_out_; }
  uint64_t resets() const { return resets_; }
  size_t rows_in_flight() const { return rows_.size(); }

  // fec-nack: wire seqs in (newest - lookback, newest)
  // that are above the live floor and not known (neither delivered nor
  // repair-recovered) -- the decoder's current erasure set, ascending.
  std::vector<uint32_t> missing_sources(uint32_t lookback) const;
  enum class SourceState : uint8_t { kUnknown, kDirect, kRecovered, kRetx, kBelowFloor };
  // kDirect = a source copy was heard; kRecovered = known via repair only;
  // kRetx = known via a retransmit only.
  SourceState source_state(uint32_t wire_seq) const;

 private:
  struct Row {
    std::map<uint64_t, uint8_t> coeffs;  // virtual seq -> coefficient
    std::vector<uint8_t> payload;
    uint64_t first_seen_ms = 0;
  };

  uint64_t unwrap(uint32_t s) const;
  // Genuinely-unrecoverable floor (the held seq, or newest_v_ - horizon_); admit/drop checks
  // use this rather than base_, which lags at newest_v_ during the opening
  // horizon after a join. See sw_decoder.cpp for the join-loss bug this fixes.
  uint64_t live_floor() const;
  void reset_state(uint64_t v);
  void advance(uint64_t newest_candidate);
  // Reduce r against existing pivot rows, normalize, insert. Newly solved
  // (seq, payload) pairs are appended to solved.
  void insert_row(Row r, std::vector<std::pair<uint64_t, std::vector<uint8_t>>>& solved);
  // How a symbol became known: a direct source copy, a repair solve
  // (including every cascade), or a retransmit body.
  enum class Origin : uint8_t { kSource, kRepair, kRetx };
  // Deliver symbol v, register known, substitute into rows, cascade.
  // origin applies to v itself; cascades are always kRepair.
  void ingest(uint64_t v, std::vector<uint8_t> sym, Origin origin,
              std::vector<std::vector<uint8_t>>& out);
  void unpack_symbol(const uint8_t* sym, std::vector<std::vector<uint8_t>>& out);

  SwConfig cfg_;
  uint64_t horizon_;
  bool hold_ = false;      // hold_floor() names the floor
  uint64_t hold_v_ = 0;
  bool have_seq_ = false;
  uint64_t newest_v_ = 0;  // highest virtual seq seen or implied
  uint64_t base_ = 0;      // state floor (inclusive)
  std::map<uint64_t, std::vector<uint8_t>> known_;  // vseq -> payload
  std::map<uint64_t, Row> rows_;                    // pivot vseq -> row
  std::set<uint64_t> recovered_await_src_;  // recovered, direct copy not yet seen
  std::set<uint64_t> retx_await_src_;       // retx-filled, direct copy not yet seen
  std::vector<uint32_t> last_out_seqs_;     // see last_out_seqs()

  uint64_t syms_delivered_ = 0, syms_recovered_ = 0, syms_abandoned_ = 0;
  uint64_t syms_recovered_arrived_ = 0;
  uint64_t syms_retx_ = 0, syms_retx_arrived_ = 0;
  uint64_t symbols_in_ = 0, symbols_dropped_bad_cfg_ = 0;
  uint64_t symbols_dropped_stale_ = 0, packets_out_ = 0, resets_ = 0, repairs_skipped_ = 0;
  int repair_window_hwm_ = 0;
  int rw_cur_ = 0, rw_prev_ = 0;   // repair_window_recent: this epoch, the last
  uint64_t rw_epoch_ms_ = 0;
  bool rw_started_ = false;

  bool wm_open_ = false, wm_valid_ = false;
  uint64_t wm_ = 0;
  uint64_t syms_abandoned_stale_ = 0;

  // --- loss episodes (LossEpisode) ---
  struct RepairSpan {
    uint64_t ws = 0, we = 0;  // covered vseqs [ws, we)
    uint32_t key = 0;         // repair_key: (ws, key) identifies the repair
  };
  std::deque<RepairSpan> repairs_seen_;  // admitted repairs, oldest first
  LossEpisode ep_;                       // the open episode (ep_open_)
  uint64_t ep_last_ = 0;                 // its last missing seq
  bool ep_open_ = false;
  std::vector<LossEpisode> episodes_;    // closed, awaiting take_episodes()
  uint64_t episode_window() const;
  // Records an admitted repair; false if it is a copy of one already seen.
  bool note_repair(uint64_t ws, uint64_t we, uint32_t key);
  // Per evicted seq: books it into the open episode (or opens one).
  // known_via: kRepair = recovered, kRetx = retx, kSource = never known
  // (abandoned).
  void note_missing(uint64_t v, Origin known_via, bool stale);
  // Closes the open episode if eviction has passed it, prunes repairs_seen_.
  void settle_episodes(uint64_t evict_end);

  // Stale boundary in the form ArrivalTracker::advance() takes: everything
  // while a boundary is open, seqs <= wm_ once closed, nothing when inactive.
  uint64_t arr_stale_end() const {
    return wm_open_ ? ~0ull : (wm_valid_ ? wm_ + 1 : 0);
  }
  uint32_t arr_guard_ = ArrivalTracker::kDefaultGuard;
  ArrivalTracker arr_;
};

}  // namespace mabur
