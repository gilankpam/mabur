#include "mabur/probe_wire.h"
#include "mabur/sw_wire.h"

namespace mabur::probe {
namespace {
uint64_t splitmix64(uint64_t& x) {
  uint64_t z = (x += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}
}  // namespace

void pack_hdr(uint8_t out[kProbeHdrLen], const ProbeHdr& h) {
  out[0] = kProbeMagic & 0xFF; out[1] = kProbeMagic >> 8;
  out[2] = h.seq & 0xFF; out[3] = (h.seq >> 8) & 0xFF;
  out[4] = (h.seq >> 16) & 0xFF; out[5] = (h.seq >> 24) & 0xFF;
  out[6] = h.profile;
  out[7] = h.enh_fid & 0xFF; out[8] = h.enh_fid >> 8;
}

bool parse_hdr(const uint8_t* p, size_t len, ProbeHdr* h) {
  if (len < kProbeHdrLen) return false;
  if ((p[0] | (p[1] << 8)) != kProbeMagic) return false;
  h->seq = static_cast<uint32_t>(p[2]) | (static_cast<uint32_t>(p[3]) << 8) |
           (static_cast<uint32_t>(p[4]) << 16) | (static_cast<uint32_t>(p[5]) << 24);
  h->profile = p[6];
  h->enh_fid = static_cast<uint16_t>(p[7] | (p[8] << 8));
  return true;
}

size_t probe_body_len(int payload_len) {
  return sw::kSwHeaderLen + static_cast<size_t>(payload_len);
}

std::vector<uint8_t> build_probe_body(const ProbeHdr& h, int payload_len) {
  if (payload_len < static_cast<int>(kProbeHdrLen)) return {};
  std::vector<uint8_t> out;
  out.reserve(probe_body_len(payload_len));
  sw::SwHeader ph;
  ph.sid = kProbeStreamId;
  ph.symbol_size = static_cast<uint16_t>(payload_len);
  ph.seq = h.seq;
  sw::pack_header(out, ph);
  out.resize(probe_body_len(payload_len));
  uint8_t* payload = out.data() + sw::kSwHeaderLen;
  pack_hdr(payload, h);
  uint64_t rng = h.seq;
  for (int k = static_cast<int>(kProbeHdrLen); k < payload_len; ++k)
    payload[k] = static_cast<uint8_t>(splitmix64(rng));
  sw::seal(out.data(), out.size());
  return out;
}

bool parse_probe_body(const uint8_t* body, size_t len, int payload_len, ProbeRx* out) {
  sw::SwHeader ph;
  // A drone and a GS that disagree on the payload size read as no probes
  // heard while the probe frame count climbs.
  if (!sw::verify(body, len, &ph) || ph.sid != kProbeStreamId || ph.symbol_size != payload_len)
    return false;
  ProbeRx rx;
  if (!parse_hdr(body + sw::kSwHeaderLen, ph.symbol_size, &rx.hdr)) return false;
  rx.n_blocks = rx.n_ok = 1;
  rx.survivors = 1;
  *out = rx;
  return true;
}
}  // namespace mabur::probe
