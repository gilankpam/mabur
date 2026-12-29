#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
namespace mabur::sw {

// The packet: every drone body that is not an RC frame is one 23-byte header
// and one FEC symbol. Sources and repairs share the header.
//
// Little-endian:
//   0  magic(u16) = kSwMagic
//   2  q_ms(u16)    TX queue wait, ms, saturating; 0 = unknown
//   4  enc_us(u16)  encoder latency, us, saturating; 0 = unknown
//   6  air_ms(u16)  drone air-clock backlog at the frame's arrival, ms; 0 = unknown
//   8  crc(u16)     crc16_ccitt over byte 10 to the symbol's end
//  10  sid(u8)      stream id; bit 7 = a re-sent packet
//  11  flags(u8)    bit0 = repair, bit1 = the packet describes its frame
//  12  symbol_size(u16)  the symbol's bytes in this packet
//  14  seq(u32)     source's own seq | repair's first covered seq
//  18  window_len(u8)
//  19  repair_key(u32)
// The three durations are stamped after the packet is built, at submit time,
// so they sit outside the checksum. symbol_size is what ends the packet: a
// radio may hand it over with bytes after it.
constexpr uint16_t kSwMagic = 0xF5C1;
constexpr size_t kSwHeaderLen = 23;
constexpr uint8_t kFlagRepair = 0x01;
// SPIKE: the packet describes its frame. window_len = the frame's source
// count n (sources and repairs alike); repair_key = frame number (high 16
// bits, one counter across the layers, so it orders frames as sent), the
// packet's index among the frame's sources or among its repairs (bits 8-15),
// and the frame's repair count r (low 8 bits). Send order inside a frame:
// sources 0..n-1, then repairs 0..r-1. A repair's key still seeds its
// coefficients.
constexpr uint8_t kFlagFrame = 0x02;
inline uint32_t frame_key(uint16_t frame_no, uint8_t idx, uint8_t r) {
  return (static_cast<uint32_t>(frame_no) << 16) | (static_cast<uint32_t>(idx) << 8) | r;
}
constexpr int kMaxWindow = 255;  // window_len is u8

struct SwHeader {
  uint8_t sid = 0;      // low 7 bits of the stream id
  bool retx = false;    // a re-sent packet
  uint16_t q_ms = 0, enc_us = 0, air_ms = 0;
  bool repair = false;
  bool frame = false;   // kFlagFrame
  uint16_t symbol_size = 0;
  uint32_t seq = 0;
  uint8_t window_len = 0;
  uint32_t repair_key = 0;
};

// Writes the header with a zero checksum: seal() the packet once its symbol
// is in place.
void pack_header(std::vector<uint8_t>& out, const SwHeader& h);
void pack_header(uint8_t* out, const SwHeader& h);
// Writes the checksum of a packet of len bytes (header + symbol).
void seal(uint8_t* pkt, size_t len);

// Reads the header without checking the checksum. False on short/bad-magic/
// unknown-flags input or type-inconsistent fields (repair with window_len 0,
// source with nonzero window_len/repair_key).
bool parse_header(const uint8_t* p, size_t len, SwHeader* h);
// parse_header, and the packet is whole and its checksum holds. The packet
// is the first kSwHeaderLen + h->symbol_size bytes of p.
bool verify(const uint8_t* p, size_t len, SwHeader* h);
// The stream id (low 7 bits) for routing, or -1 on a short or bad-magic
// header. A corrupt packet may be misrouted; verify() then refuses it.
int peek_sid(const uint8_t* p, size_t len);

// Stamp the durations of a built packet (no-op on a short one).
void set_q_ms(uint8_t* pkt, size_t len, uint16_t ms);
void set_enc_us(uint8_t* pkt, size_t len, uint16_t us);
void set_air_ms(uint8_t* pkt, size_t len, uint16_t ms);
// Marks a stored packet as a re-send and seals it again.
void mark_retx(uint8_t* pkt, size_t len);

// FROZEN coefficient contract (pinned by tests/vectors/sw.json against
// tools/pyref/sw_fec.py): splitmix64 seeded with repair_key, one draw per
// window position, low byte mapped to [1,255] via (b % 255) + 1. Coefficient
// i scales source symbol (window_start + i). Never zero, so every repair
// covers its full window.
void repair_coeffs(uint32_t repair_key, int window_len, uint8_t* out);

}  // namespace mabur::sw

namespace mabur {
// Stream ids: 0 base video, 1 enhance video.
constexpr uint8_t kMspStreamId = 4;    // MSP DisplayPort OSD, to the GS MspSink
constexpr uint8_t kProbeStreamId = 5;  // rate probes, to the GS ProbeTrack
constexpr uint8_t kRetxMark = 0x80;
constexpr uint8_t kStreamIdMask = 0x7F;
}  // namespace mabur
