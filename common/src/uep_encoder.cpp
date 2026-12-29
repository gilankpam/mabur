#include "mabur/uep_encoder.h"
#include "mabur/sw_wire.h"
#include "mabur/video_blocks.h"

#include <algorithm>

namespace mabur {
namespace {
// One random seq per layer so a restarted encoder lands far from its
// predecessor's stream (see uep_encoder.h class comment / SwEncoder's
// initial_seq doc). Seeded once per UepEncoder instance from
// std::random_device, not per layer, so the two draws aren't correlated by
// a shared reseed.
std::array<uint32_t, 2> random_initial_seqs() {
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_int_distribution<uint32_t> dist;
  std::array<uint32_t, 2> seqs;
  for (auto& s : seqs) s = dist(gen);
  return seqs;
}

// The fragment size a frame may use: the place to step over a packet length
// the radio does not deliver. No such length is known in the scanned range.
// A short symbol is never as long as the symbol of another block count: a
// receiver that follows the sender's block count reads the count off that
// length.
int air_len_usable(int usable, int max_usable) {
  usable = std::min(usable, max_usable);
  const int sym = usable + static_cast<int>(Fragmenter::kHdrLen) + 2;
  for (int blocks : {2, 4})
    if (sym == video_symbol_size(blocks) && usable < max_usable) return usable + 1;
  return usable;
}
}  // namespace

UepEncoder::UepEncoder(const std::array<UepLayerCfg, 2>& layers, int flush_ms,
                       FecWorker* worker)
    : layers_{[&] {
        const auto seq = random_initial_seqs();
        return std::array<Layer, 2>{Layer(layers[0], 0, seq[0], worker),
                                     Layer(layers[1], 1, seq[1], worker)};
      }()},
      flush_ms_(flush_ms) {}

SwEnvSink UepEncoder::env_sink(Layer& layer, const UepBodySink& sink) {
  return [&layer, &sink](const uint8_t* env, size_t n) {
    if (layer.tap) {
      sw::SwHeader h;
      if (sw::parse_header(env, n, &h) && !h.repair) (*layer.tap)(layer.sid, h.seq, env, n);
    }
    auto b = layer.packer.add_one(env, n);
    if (!b.empty()) sink(UepBody{layer.sid, std::move(b)});
  };
}

void UepEncoder::set_source_tap(UepSourceTap tap) {
  tap_ = std::move(tap);
  for (auto& l : layers_) l.tap = tap_ ? &tap_ : nullptr;
}

void UepEncoder::emit_flush(Layer& layer, const UepBodySink& sink) {
  auto b = layer.packer.flush_one();
  if (!b.empty()) sink(UepBody{layer.sid, std::move(b)});
}

void UepEncoder::drain_layer(Layer& layer, std::vector<UepBody>& out, bool join) {
  const UepBodySink sink = [&](UepBody&& b) { out.push_back(std::move(b)); };
  const SwEnvSink es = env_sink(layer, sink);
  layer.sw.flush(es);
  if (join)
    for (auto& e : layer.sw.finish()) es(e.data(), e.size());
  emit_flush(layer, sink);
}

void UepEncoder::add_frame(int stream_id, const uint8_t* data, size_t len,
                           uint64_t now_ms, const UepBodySink& sink) {
  int sid = std::clamp(stream_id, 0, kNumStreams - 1);
  Layer& layer = layers_[static_cast<size_t>(sid)];
  if (layer.shed) {
    ++layer.dropped_count;
    return;
  }
  // Declares the frame before fragmenting it so SwEncoder keeps its repairs
  // inside it and knows how much of its tail to hold (frame_hold_syms): n is
  // Fragmenter::chunk_count's exact chunk count, which fragment() below will
  // also produce, one SwEncoder seal per chunk (modulo the usual
  // concatenation packing).
  size_t n = Fragmenter::chunk_count(len, layer.usable);
  // Equal-size packets: a frame that fits one window is cut into its n
  // packets evenly, so none of them carries padding beyond n - 1 bytes.
  int usable = layer.usable;
  size_t sym = 0;
  if (layer.bpb == 1 && len > 0 && n <= static_cast<size_t>(layer.sw.window())) {
    usable = static_cast<int>((len + n - 1) / n);
    if (sweep_hi_ > sweep_lo_) {
      // SPIKE length scan: frame k is sent at a packet size set by its number.
      const int u = sweep_lo_ + frame_no_ % (sweep_hi_ - sweep_lo_ + 1) -
                    static_cast<int>(Fragmenter::kHdrLen) - 2;
      if (u >= 1 && u <= layer.usable &&
          Fragmenter::chunk_count(len, u) <= static_cast<size_t>(layer.sw.window()))
        usable = u;
    }
    usable = air_len_usable(usable, layer.usable);
    n = Fragmenter::chunk_count(len, usable);
    sym = static_cast<size_t>(usable) + Fragmenter::kHdrLen + 2;
  }
  layer.sw.begin_frame(
      n, frame_hold_syms(n, layer.sw.window(), layer.sw.overhead(), layer.bpb), frame_no_++, sym);
  const SwEnvSink es = env_sink(layer, sink);
  // Fragment header + frame bytes go straight into the envelope buffer as
  // two spans: no fragment vector, no envelope vector, no packer copies.
  layer.frag.fragment(data, len, usable,
                      [&](const uint8_t* hdr, const uint8_t* chunk, size_t n2) {
                        layer.sw.add_packet(hdr, Fragmenter::kHdrLen, chunk, n2, es);
                      });
  // The frame's sources close their body first; the frame-end repairs go in
  // the next one, so a lost body takes either the sources or their repairs,
  // never both. seal() closes the partial tail symbol without spending its
  // credit — begin_frame already arranged for the held tail to cover it;
  // flush() then spends the frame's remaining credit (the held tail plus
  // any front fraction), rounded up and built inline; a declared frame gets
  // no separate tail repair. Also flush the SBI packer's pending group
  // after each step as a short body — otherwise envelopes just sealed
  // above sit buffered until a future frame's envelopes happen to fill the
  // group, defeating the "ship now" point of the frame-end seal.
  layer.sw.seal(es);
  emit_flush(layer, sink);
  layer.sw.flush(es);
  emit_flush(layer, sink);
  layer.last_activity_ms = now_ms;
  layer.has_activity = true;
}

std::vector<UepBody> UepEncoder::add_frame(int stream_id, const uint8_t* data,
                                           size_t len, uint64_t now_ms) {
  std::vector<UepBody> out;
  add_frame(stream_id, data, len, now_ms,
            [&](UepBody&& b) { out.push_back(std::move(b)); });
  return out;
}

void UepEncoder::collect(const UepBodySink& sink) {
  for (int sid = 0; sid < kNumStreams; ++sid) {
    Layer& layer = layers_[static_cast<size_t>(sid)];
    // Read idle BEFORE the drain: idle means every repair is already in
    // the done list, so the flush below ships a complete group. Reading it
    // after could see a job finish between the two and strand its envelope
    // as a one-block body at the next harvest.
    const bool idle = !layer.sw.repairs_outstanding();
    layer.sw.collect(env_sink(layer, sink));
    if (idle) emit_flush(layer, sink);
  }
}

std::vector<UepBody> UepEncoder::poll(uint64_t now_ms) {
  std::vector<UepBody> out;
  for (int sid = 0; sid < kNumStreams; ++sid) {
    Layer& layer = layers_[static_cast<size_t>(sid)];
    if (!layer.has_activity) continue;
    if (now_ms - layer.last_activity_ms < static_cast<uint64_t>(flush_ms_)) continue;

    drain_layer(layer, out, /*join=*/false);
  }
  return out;
}

std::vector<UepBody> UepEncoder::flush_all() {
  std::vector<UepBody> out;
  for (int sid = 0; sid < kNumStreams; ++sid) {
    Layer& layer = layers_[static_cast<size_t>(sid)];
    drain_layer(layer, out, /*join=*/true);
  }
  return out;
}

void UepEncoder::set_overhead(double ov) {
  for (auto& l : layers_) l.sw.set_overhead(ov);
}

void UepEncoder::set_layer_overhead(int stream_id, double ov) {
  int sid = std::clamp(stream_id, 0, kNumStreams - 1);
  layers_[static_cast<size_t>(sid)].sw.set_overhead(ov);
}

void UepEncoder::set_shed(int stream_id, bool shed) {
  layers_[static_cast<size_t>(stream_id)].shed = shed;
}

bool UepEncoder::drop_if_shed(int stream_id) {
  int sid = std::clamp(stream_id, 0, kNumStreams - 1);
  Layer& layer = layers_[static_cast<size_t>(sid)];
  if (!layer.shed) return false;
  ++layer.dropped_count;
  return true;
}

uint64_t UepEncoder::dropped(int stream_id) const {
  return layers_[static_cast<size_t>(stream_id)].dropped_count;
}

SwEncoder::SwFecGauge UepEncoder::take_fec_gauge(int stream_id) {
  int sid = std::clamp(stream_id, 0, kNumStreams - 1);
  return layers_[static_cast<size_t>(sid)].sw.take_fec_gauge();
}

}  // namespace mabur
