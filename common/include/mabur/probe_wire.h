#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace mabur::probe {

// Magic of the probe header that opens a probe body's payload.
constexpr uint16_t kProbeMagic = 0xF5A5;

// Probe header length: magic(u16) + seq(u32) + profile(u8) + enh_fid(u16).
constexpr size_t kProbeHdrLen = 9;

// Probe header: enh frame's candidate rung parameters.
struct ProbeHdr {
  uint32_t seq = 0;      // enh AU sequence number
  uint8_t profile = 0;   // codec profile
  uint16_t enh_fid = 0;  // enh frame id
};

// Packs a probe header into its 9-byte wire format (little-endian, magic first).
void pack_hdr(uint8_t out[kProbeHdrLen], const ProbeHdr& h);

// Parses a probe header from wire format. Returns false on short buffer or
// bad magic. Otherwise, h is filled and returns true.
bool parse_hdr(const uint8_t* p, size_t len, ProbeHdr* h);

// A probe body is one packet on kProbeStreamId: the packet header, then a
// payload of payload_len bytes = the probe header and a fill drawn from its
// seq.
size_t probe_body_len(int payload_len);
std::vector<uint8_t> build_probe_body(const ProbeHdr& h, int payload_len);

// A probe body that arrived whole.
struct ProbeRx {
  ProbeHdr hdr;
  int n_blocks = 0;       // always 1: a probe body is one packet
  uint32_t survivors = 0; // bit 0
  int n_ok = 0;           // 1
};

// False when the body is not a whole probe packet of that payload size.
bool parse_probe_body(const uint8_t* body, size_t len, int payload_len, ProbeRx* out);

}  // namespace mabur::probe
