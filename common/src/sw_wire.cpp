#include "mabur/sw_wire.h"

namespace mabur::sw {
namespace {
uint64_t splitmix64(uint64_t& s) {
  uint64_t z = (s += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}
uint16_t rd16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t rd32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
void wr16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}
void wr32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
}
}  // namespace

void pack_header(uint8_t* p, const SwHeader& h) {
  wr16(p, kSwMagic);
  wr16(p + 2, h.q_ms);
  wr16(p + 4, h.enc_us);
  wr16(p + 6, h.air_ms);
  p[8] = static_cast<uint8_t>((h.sid & kStreamIdMask) | (h.retx ? kRetxMark : 0));
  p[9] = static_cast<uint8_t>((h.repair ? kFlagRepair : 0) | (h.frame ? kFlagFrame : 0));
  wr16(p + 10, h.symbol_size);
  wr32(p + 12, h.seq);
  p[16] = h.window_len;
  wr32(p + 17, h.repair_key);
}

void pack_header(std::vector<uint8_t>& out, const SwHeader& h) {
  const size_t off = out.size();
  out.resize(off + kSwHeaderLen);
  pack_header(out.data() + off, h);
}

bool parse_header(const uint8_t* p, size_t len, SwHeader* h) {
  if (len < kSwHeaderLen || rd16(p) != kSwMagic) return false;
  const uint8_t flags = p[9];
  if (flags & static_cast<uint8_t>(~(kFlagRepair | kFlagFrame))) return false;
  h->q_ms = rd16(p + 2);
  h->enc_us = rd16(p + 4);
  h->air_ms = rd16(p + 6);
  h->sid = p[8] & kStreamIdMask;
  h->retx = (p[8] & kRetxMark) != 0;
  h->repair = (flags & kFlagRepair) != 0;
  h->frame = (flags & kFlagFrame) != 0;
  h->symbol_size = rd16(p + 10);
  h->seq = rd32(p + 12);
  h->window_len = p[16];
  h->repair_key = rd32(p + 17);
  if (h->repair || h->frame) {
    if (h->window_len == 0) return false;
  } else {
    if (h->window_len != 0 || h->repair_key != 0) return false;
  }
  return true;
}

bool verify(const uint8_t* p, size_t len, SwHeader* h) {
  if (!parse_header(p, len, h)) return false;
  return h->symbol_size > 0 && len >= kSwHeaderLen + h->symbol_size;
}

int peek_sid(const uint8_t* p, size_t len) {
  if (len < kSwHeaderLen || rd16(p) != kSwMagic) return -1;
  return p[8] & kStreamIdMask;
}

void set_q_ms(uint8_t* pkt, size_t len, uint16_t ms) { if (len >= kSwHeaderLen) wr16(pkt + 2, ms); }
void set_enc_us(uint8_t* pkt, size_t len, uint16_t us) { if (len >= kSwHeaderLen) wr16(pkt + 4, us); }
void set_air_ms(uint8_t* pkt, size_t len, uint16_t ms) { if (len >= kSwHeaderLen) wr16(pkt + 6, ms); }
void mark_retx(uint8_t* pkt, size_t len) {
  if (len >= kSwHeaderLen) pkt[8] |= kRetxMark;
}

void repair_coeffs(uint32_t repair_key, int window_len, uint8_t* out) {
  uint64_t s = repair_key;
  for (int i = 0; i < window_len; ++i)
    out[i] = static_cast<uint8_t>((splitmix64(s) & 0xFF) % 255 + 1);
}

}  // namespace mabur::sw
