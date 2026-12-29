#pragma once
// TX side of the bench: app packets → SwEncoder → SbiPacker → complete SBI
// radio bodies. Mirrors UepEncoder's single-layer wiring (common/src/
// uep_encoder.cpp pack_envs/drain_layer) minus the UEP ladder — the bench
// measures the link through the same encode path with one deliberate
// stream. No Fragmenter: bench packets are already sized to fit one symbol.
#include <cstdint>
#include <utility>
#include <vector>

#include "bench_wire.h"
#include "mabur/sw_encoder.h"
#include "mabur/sw_wire.h"

namespace linkbench {

struct FecParams {
  double overhead = 0.5;  // repair symbols per source symbol (wfb-ng default)
  int symbol_size = 64;
  int window = 128;  // sliding-window repair span, in symbols

  mabur::SwConfig sw() const {
    mabur::SwConfig c;
    c.symbol_size = symbol_size;
    c.window = window;
    c.overhead = overhead;
    c.sid = kBenchStreamId;
    return c;
  }
  int envelope_len() const {
    return static_cast<int>(mabur::sw::kSwHeaderLen) + symbol_size;
  }
};

class TxPipeline {
 public:
  // initial_seq forwards to SwEncoder (default 0, so tests stay
  // deterministic); live tx_main passes a random draw so a restarted bench
  // run doesn't land within SwDecoder's kResetSpan of its predecessor and
  // get read as stale (final-review Critical, see sw_encoder.h).
  explicit TxPipeline(const FecParams& p, uint32_t initial_seq = 0)
      : p_(p),
        sw_(p.sw(), initial_seq) {}

  // Feeds one app packet; appends the packets it completes to out.
  void add_packet(const uint8_t* data, size_t len,
                  std::vector<std::vector<uint8_t>>& out) {
    for (auto& env : sw_.add_packet(data, len)) out.push_back(std::move(env));
  }

  // Seals the pending partial symbol (and its tail repair, if one is due).
  void flush(std::vector<std::vector<uint8_t>>& out) {
    for (auto& env : sw_.flush()) out.push_back(std::move(env));
  }

  uint64_t sources_sent() const { return sw_.sources_out(); }
  uint64_t repairs_sent() const { return sw_.repairs_out(); }
  size_t oversize_drops() const { return sw_.oversize_drops(); }

 private:
  FecParams p_;
  mabur::SwEncoder sw_;
};

}  // namespace linkbench
