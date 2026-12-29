#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>
namespace mabur {

// How many of a declared frame's trailing seals hold their repair credit to
// the frame end (SwEncoder::begin_frame's hold_syms argument): 0 if overhead
// disables repairs; the whole frame if it fits in one window (nothing to
// spend early, the frame end covers it all); otherwise the number of seals
// whose combined credit rounds up to one body's worth of repair blocks,
// capped at the window (a repair can't cover more than that) and at the
// frame itself. UepEncoder computes this per frame so a frame that fits the
// window holds every repair to its end, while a bigger one spends the
// front as usual and only holds its tail.
size_t frame_hold_syms(size_t n_syms, int window, double overhead, int blocks_per_body);

// The video layers' window: the most symbols of its own frame one repair
// covers. It bounds the build cost, repairs x window grows with the square of
// the frame size; a bigger frame falls under frame_hold_syms's tail rule.
constexpr int kFrameWindowCap = 128;

// Receives one complete envelope (header + symbol) the moment it is sealed
// or built. The pointer is valid only for the call.
using SwEnvSink = std::function<void(const uint8_t* env, size_t len)>;

// Config for the systematic sliding-window RLC FEC scheme (the sole FEC
// scheme; block RS is retired).
// window is the most symbols one repair covers, [2, 255] (wire u8); a
// declared frame's repairs also stop at its first symbol (begin_frame).
struct SwConfig {
  int symbol_size = 64;
  int window = 128;
  double overhead = 0.25;  // repair symbols per source symbol
  uint8_t sid = 0;         // stream id written in every packet
  int max_packet_size() const { return symbol_size - 2; }
};

// Systematic sliding-window encoder: packets concatenation-pack into
// fixed-size symbols (2-byte LE length prefix, zero pad, a packet NEVER
// spans two symbols), but each sealed symbol ships immediately as a source
// envelope — no block accumulation. Repairs are GF(256) linear combinations
// of the last <=window sealed symbols (coefficients from sw::repair_coeffs),
// emitted by a credit system: credit += overhead per seal, one repair per
// whole credit. Overlapping repair windows spread protection across
// subsequent air frames, buying time diversity without delaying sources.
// Between begin_frame and flush() a repair covers only that frame's symbols:
// one that also covered a lost earlier frame could not be solved, so one
// dropout would cost the frames after it too.
//
// A caller that declares its frame boundaries with begin_frame holds the
// tail of each frame's repair credit to that frame's flush() instead of
// spending it as it accrues: a repair spent mid-frame only covers symbols
// sent before it, so a loss late in a frame would otherwise have to wait
// for the next frame of its layer to be repaired. Only the tail is held —
// frame_hold_syms picks how much — so a frame that fits in one window
// holds everything, while a bigger one still spends its front normally and
// holds just enough for the frame end to cover with one more body's worth
// of repair blocks.
class SwEncoder {
 public:
  // initial_seq seeds next_seq_ (default 0, which is what every existing
  // unit test and golden vector pins — do not change the default). A fresh
  // encoder instance MUST start >kResetSpan (sw_decoder.cpp) away from any
  // prior run's seqs with high probability, or a restarted drone's stream
  // is dropped as stale for its predecessor's lifetime: callers that
  // survive process restarts (UepEncoder, linkbench tx_main) should pass a
  // random draw (residual collision odds ~2^-11 against kResetSpan=2^20
  // over a ~2^32 seq space).
  explicit SwEncoder(const SwConfig& cfg, uint32_t initial_seq = 0);

  // Declares the next frame: n_syms is the caller's best guess at how many
  // symbols it will seal (the actual count sent before the next flush() may
  // differ — the hold is sized on the guess, nothing more), and hold_syms
  // (frame_hold_syms's return) is how many of its trailing seals hold their
  // credit until that flush() closes the frame. Until then repairs cover only
  // symbols sealed since this call. Repairs credited before the held tail
  // still spend as usual, so a frame bigger than the window is protected
  // throughout, not just at its end. The caller is expected to follow with
  // exactly that frame's add_packet calls and one flush(), but a declared
  // count the actual seals over- or undershoot is tolerated: the hold
  // boundary just lands wherever frame_seals_ crosses frame_front_,
  // right-sized guess or not.
  // sym_size: this frame's symbols are cut to that many bytes on the wire
  // (sources and repairs alike), so a frame that does not fill its packets
  // sends no padding. 0 or a frame without frame info = the configured size.
  void begin_frame(size_t n_syms, size_t hold_syms, int frame_no = -1, size_t sym_size = 0);

  // The configured repair-symbols-per-source-symbol ratio (SwConfig::overhead),
  // for a caller sizing frame_hold_syms's hold from this encoder's own config.
  double overhead() const { return cfg_.overhead; }

  // The window actually in effect (SwConfig::window clamped to [2,
  // sw::kMaxWindow] at construction), for the same frame_hold_syms sizing —
  // the caller's raw config value may sit outside that range.
  int window() const { return cfg_.window; }

  // Feeds one packet. Returns any envelopes that became due: at most one
  // source (a symbol sealed to make room) plus credited repairs. A packet
  // larger than max_packet_size() returns empty and counts oversize_drops().
  std::vector<std::vector<uint8_t>> add_packet(const uint8_t* data, size_t len);

  // Sink forms (copy/alloc diet): the same envelopes in the
  // same order, delivered through sink instead of returned as vectors.
  // Sources are sealed in place in a reusable buffer — no per-envelope
  // allocation on the hot path. The two-span overload appends a followed
  // by b as ONE packet (fragment header + frame bytes), so the fragment
  // never exists as its own vector. The vector forms are these plus a
  // copying sink; every golden vector pins them.
  void add_packet(const uint8_t* data, size_t len, const SwEnvSink& sink);
  void add_packet(const uint8_t* a, size_t alen, const uint8_t* b, size_t blen,
                  const SwEnvSink& sink);
  void flush(const SwEnvSink& sink);
  // Seals a partially-filled symbol (if any) with its credited repairs and
  // nothing more: lets UepEncoder close the frame's source body before
  // flush() emits the frame-end repairs into a body of their own.
  void seal(const SwEnvSink& sink) { seal_current(sink); }

  // Seals a partially-filled symbol (if any), then either closes a
  // begin_frame'd frame -- spending its held tail credit as the frame-end
  // batch (ceil(credit) repairs, built inline so they leave with the
  // frame) -- or, for an undeclared stream, emits one tail repair so a
  // burst tail is recoverable without waiting for the next source. The
  // tail repair fires at most once per sealed source (idle re-flushes are
  // no-ops, so UepEncoder's repeated poll cannot spam repairs).
  std::vector<std::vector<uint8_t>> flush();

  // Takes effect immediately (no block boundary to wait for).
  void set_overhead(double overhead) { cfg_.overhead = overhead; }

  bool has_pending() const { return cur_len_ != 0; }
  size_t oversize_drops() const { return oversize_drops_; }
  uint64_t sources_out() const { return sources_out_; }
  uint64_t repairs_out() const { return repairs_out_; }

  // Cumulative cost of the repairs built as declared frames end; the reader
  // diffs across report windows.
  struct SwFecGauge {
    uint64_t frame_end_repairs = 0; // repairs built in a begin_frame'd flush()
    uint64_t frame_end_us = 0;      // wall µs spent building them AND
                                     // running the whole downstream sink
                                     // call on each one
  };
  SwFecGauge take_fec_gauge() const { return {gauge_frame_end_repairs_, gauge_frame_end_us_}; }

 private:
  // Sealed symbols live in one contiguous 16 B-aligned fixed-stride ring of
  // cfg_.window rows: a repair is built at its seal from the newest window.

  void append_to_current(const uint8_t* a, size_t alen, const uint8_t* b, size_t blen);
  void seal_current(const SwEnvSink& sink);
  // Pure reader of ring rows [start_slot, start_slot + window_len).
  std::vector<uint8_t> build_repair(uint32_t repair_key, uint32_t header_seq,
                                    int window_len, size_t start_slot, bool frame = false,
                                    size_t sym = 0) const;

  // Builds one repair over the newest window (a declared frame: over its
  // own symbols only) and hands it to sink.
  void emit_repair(const SwEnvSink& sink);
  // A declared frame's k repairs, built together and handed to sink in order.
  void emit_frame_repairs(size_t k, const SwEnvSink& sink);

  SwConfig cfg_;
  size_t stride_ = 0, cap_ = 0, count_ = 0, next_slot_ = 0;
  size_t slots_ = 0, rstride_ = 0;  // ring slots (window + 1) and bytes per slot (header room + stride_)
  uint8_t* sym_at(size_t slot) const { return ring_ + slot * rstride_ + 32; }
  std::vector<uint8_t> ring_raw_;
  uint8_t* ring_ = nullptr;  // 16B-aligned base inside ring_raw_
  // The symbol being filled sits in ring slot next_slot_; cur_len_ = payload
  // bytes so far. Its header is written in front of it at seal.
  size_t cur_len_ = 0;
  uint32_t next_seq_ = 0;   // seq the next sealed symbol gets
  uint32_t repair_key_ = 0;
  double credit_ = 0.0;
  bool tail_repair_pending_ = false;
  // begin_frame state: while frame_active_, seal_current holds a seal's
  // credit (instead of spending it) once frame_seals_ exceeds frame_front_
  // (n_syms minus the hold), and no repair covers more than the last
  // frame_seals_ symbols; flush() closes the frame and spends what's held.
  bool frame_active_ = false;
  size_t frame_front_ = 0;
  size_t frame_seals_ = 0;
  // SPIKE: the frame's packets carry its number and counts (kFlagFrame).
  // Only a frame that holds every repair to its end has a repair count
  // known at its first source.
  bool frame_info_ = false;
  uint16_t frame_no_ = 0;
  uint8_t frame_n_ = 0, frame_r_ = 0, frame_ridx_ = 0;
  std::vector<uint8_t> rep_buf_;  // a frame's repair packets while they are built
  size_t fs_ = 0;   // symbol bytes on the wire for the frame in progress
  uint64_t sources_out_ = 0, repairs_out_ = 0;
  size_t oversize_drops_ = 0;

  uint64_t gauge_frame_end_repairs_ = 0, gauge_frame_end_us_ = 0;
};

}  // namespace mabur
