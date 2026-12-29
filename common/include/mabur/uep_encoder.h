#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <random>
#include <vector>

#include "mabur/fec_worker.h"
#include "mabur/frag.h"
#include "mabur/sbi.h"
#include "mabur/sw_encoder.h"
#include "mabur/sw_wire.h"

namespace mabur {

// Per-layer configuration: the sliding-window scheme knobs plus how many FEC
// envelopes SbiPacker groups into one radio body for this layer.
struct UepLayerCfg {
  SwConfig fec;
  int blocks_per_body = 4;
};

// One radio-bound body plus which layer's SBI stream it belongs to.
struct UepBody {
  uint8_t stream_id;
  std::vector<uint8_t> body;
  // Steady-clock ms at TxQueue push; the tx thread turns it into the SBI
  // q_ms duration at pop. 0 = never stamped (dry-run, tests) → q_ms 0 =
  // unknown on the wire. Drone-local, never serialized itself.
  uint32_t enqueued_ms = 0;
  // Steady-clock µs sampled immediately before the push (unlike enqueued_ms,
  // which inherits the hot loop's top-of-iteration stamp and therefore spans
  // the venc-ring wait + FEC CPU too — dq-spike finding). Feeds
  // the drone-local dq_split gauge only; 0 = never stamped.
  uint64_t pushed_us = 0;
  // True only for the body carrying fragment index 0 of its AU — the one
  // whose q_ms the GS latches as the frame's dq. Lets the tx thread report
  // a queue-wait figure directly comparable to the GS dq segment.
  bool au_first = false;
};

// Receives each body the instant its SBI group seals, while later FEC blocks
// of the same frame are still being packed. The hot loop's sink hands the
// body straight to the TxQueue so the radio drains in parallel with the
// remaining GF256/SBI CPU (dq-spike: the accumulate-then-push
// shape serialized ~3.4 ms of that CPU in front of an idle radio).
using UepBodySink = std::function<void(UepBody&&)>;

// fec-nack: every SOURCE envelope a layer seals, as it
// seals (sid, wire seq, envelope bytes). Feeds the drone's retransmit ring.
// Called on the hot thread; must not block.
using UepSourceTap = std::function<void(uint8_t sid, uint32_t seq, const uint8_t* env, size_t len)>;

// Composes Fragmenter + SwEncoder + SbiPacker into one independent pipeline
// per SVC temporal layer (stream_id 0..1), giving each layer its own
// fragmentation sequence, sliding-window FEC redundancy, and SBI sub-block
// framing.
//
// No reorder-buffer stage: sources ship in the body they were sealed in, and
// each frame's repairs follow it and cover only that frame.
//
// Each layer's SwEncoder starts at a random seq (std::random_device seeding
// one std::mt19937, one draw per layer) rather than 0: a restarted maburd
// re-sending seq 0 within SwDecoder's kResetSpan of the predecessor's last
// seq is otherwise dropped as stale for that predecessor's entire lifetime
// (final-review Critical). This only affects live process startup — it does
// not change any wire byte for a given seq.
class UepEncoder {
 public:
  static constexpr int kNumStreams = 2;

  // worker: optional shared async FEC worker handed to every layer's
  // SwEncoder (see sw_encoder.h). nullptr = fully synchronous, today's
  // exact behavior.
  UepEncoder(const std::array<UepLayerCfg, 2>& layers, int flush_ms = 15,
             FecWorker* worker = nullptr);

  // Frame-unit ingest: data = FrameHdr + Annex-B frame, stream_id already
  // chosen by the caller (classify_frame + the producer's IDR flag). Drops
  // the frame if that stream is shed (counted in dropped()), otherwise
  // declares the frame to that layer's SwEncoder (begin_frame, sized from
  // Fragmenter::chunk_count and frame_hold_syms) before fragmenting
  // (usable = fec.max_packet_size() - Fragmenter::kHdrLen) and feeding each
  // fragment through the sliding-window encoder and SBI packer; seal() then
  // flush() close the frame, spending its held tail credit as the
  // frame-end repair batch (docs/airtime-model.md "Repairs at the frame
  // end") instead of a separate tail repair.
  std::vector<UepBody> add_frame(int stream_id, const uint8_t* data, size_t len,
                                 uint64_t now_ms);

  // Streaming variant of the above: identical bodies in identical order,
  // delivered through sink as each one seals instead of accumulated into a
  // vector (see UepBodySink). The vector overload is this one plus a
  // push_back sink.
  void add_frame(int stream_id, const uint8_t* data, size_t len,
                 uint64_t now_ms, const UepBodySink& sink);

  // Flushes any layer that has pending (unflushed) data and has been idle
  // (no add_frame activity) for >= flush_ms.
  std::vector<UepBody> poll(uint64_t now_ms);

  // Flushes every layer in stream_id ascending order: sliding-window flush,
  // join the async worker (SwEncoder::finish), feed each resulting envelope
  // to the SBI packer, then SBI flush. Shutdown/replay only.
  std::vector<UepBody> flush_all();

  // Between-frames harvest (fec-join-delete): for each layer,
  // packs the repairs the worker has finished since the last drain and,
  // once that layer has nothing outstanding, flushes the packer's partial
  // group as a short body so the frame's last repairs ship now instead of
  // riding with the next frame. Never waits. The hot loop calls it on
  // every venc-ring read timeout (≤5 ms apart).
  void collect(const UepBodySink& sink);
  bool repairs_outstanding(int sid) const {
    return layers_[static_cast<size_t>(sid)].sw.repairs_outstanding();
  }

  // Sets both layers' FEC overhead to ov, literal — no scaling, no clamp
  // beyond SwEncoder's own.
  void set_overhead(double ov);

  // Sets one layer's FEC overhead to ov, literal (apply_op_to_uep's and the
  // debug-HTTP override's knob).
  void set_layer_overhead(int stream_id, double ov);
  // SPIKE length scan: frame k goes out at symbol size lo + k % (hi - lo + 1)
  // where the frame fits one window at that size. lo >= hi turns it off.
  void set_len_sweep(int lo, int hi) { sweep_lo_ = lo; sweep_hi_ = hi; }

  void set_shed(int stream_id, bool shed);

  // SPIKE (fec-nack): install/clear the source-envelope tap (see UepSourceTap).
  void set_source_tap(UepSourceTap tap);

  // True — and the drop is booked in dropped(stream_id) — when that layer is
  // shed. Lets callers skip per-frame work for shed frames BEFORE committing
  // resources (FramePipeline checks this before allocating a frame_id, so
  // sustained shed never punches id gaps into the GS FrameStream). Same
  // sid clamping as add_frame.
  bool drop_if_shed(int stream_id);

  uint64_t dropped(int stream_id) const;

  // Per-layer async-FEC gauge passthrough (fec-compute handover);
  // see SwEncoder::SwFecGauge for field semantics + the window-max reset.
  // Same sid clamping as add_frame; hot-thread-only like the rest.
  SwEncoder::SwFecGauge take_fec_gauge(int stream_id);

 private:
  struct Layer {
    Fragmenter frag;
    SwEncoder sw;
    SbiPacker packer;
    uint8_t sid;  // this layer's SBI stream id (so env_sink captures two pointers: fits std::function's inline buffer, no heap per frame)
    int usable;
    int bpb;  // UepLayerCfg::blocks_per_body, for sizing frame_hold_syms's
              // one-body-of-repairs target
    bool shed = false;
    uint64_t dropped_count = 0;
    uint64_t last_activity_ms = 0;
    bool has_activity = false;
    const UepSourceTap* tap = nullptr;  // SPIKE (fec-nack): UepEncoder::tap_ or null

    Layer(const UepLayerCfg& cfg, uint8_t sid, uint32_t initial_seq,
          FecWorker* worker)
        : sw(cfg.fec, initial_seq, worker),
          packer(static_cast<int>(sw::kSwHeaderLen) + cfg.fec.symbol_size,
                 cfg.blocks_per_body, sid),
          sid(sid),
          usable(cfg.fec.max_packet_size() -
                 static_cast<int>(Fragmenter::kHdrLen)),
          bpb(cfg.blocks_per_body) {}
  };

  // The hot-path envelope sink: one envelope in, at most one body out to
  // sink (copy/alloc diet — no envelope vectors in between).
  static SwEnvSink env_sink(Layer& layer, const UepBodySink& sink);
  UepSourceTap tap_;  // SPIKE (fec-nack)
  static void emit_flush(Layer& layer, const UepBodySink& sink);
  // Flush tail: sliding-window flush (+ the joining finish() when join is
  // set — flush_all only; poll() runs on the hot loop and must not wait)
  // then the SBI packer flush.
  void drain_layer(Layer& layer, std::vector<UepBody>& out, bool join);

  std::array<Layer, 2> layers_;
  // SPIKE length scan: packet (symbol) sizes [lo, hi] stepped by frame number.
  int sweep_lo_ = 0, sweep_hi_ = 0;
  uint16_t frame_no_ = 0;   // SPIKE: one counter across the layers, sent in every packet
  int flush_ms_;
};

}  // namespace mabur
