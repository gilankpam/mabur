#include "mabur/sw_wire.h"

namespace mabur::sw {
namespace {
uint64_t splitmix64(uint64_t& s) {
  uint64_t z = (s += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}
void put16(std::vector<uint8_t>& o, uint16_t v) {
  o.push_back(static_cast<uint8_t>(v & 0xFF));
  o.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}
void put32(std::vector<uint8_t>& o, uint32_t v) {
  for (int i = 0; i < 4; ++i) o.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
}
uint16_t rd16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t rd32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
}  // namespace

void pack_header(uint8_t* p, const SwHeader& h) {
  p[0] = static_cast<uint8_t>(kSwMagic & 0xFF);
  p[1] = static_cast<uint8_t>(kSwMagic >> 8);
  p[2] = static_cast<uint8_t>((h.repair ? kFlagRepair : 0) | (h.frame ? kFlagFrame : 0));
  p[3] = static_cast<uint8_t>(h.symbol_size & 0xFF);
  p[4] = static_cast<uint8_t>(h.symbol_size >> 8);
  p[5] = static_cast<uint8_t>(h.seq & 0xFF);
  p[6] = static_cast<uint8_t>((h.seq >> 8) & 0xFF);
  p[7] = static_cast<uint8_t>((h.seq >> 16) & 0xFF);
  p[8] = static_cast<uint8_t>(h.seq >> 24);
  p[9] = h.window_len;
  p[10] = static_cast<uint8_t>(h.repair_key & 0xFF);
  p[11] = static_cast<uint8_t>((h.repair_key >> 8) & 0xFF);
  p[12] = static_cast<uint8_t>((h.repair_key >> 16) & 0xFF);
  p[13] = static_cast<uint8_t>(h.repair_key >> 24);
}

void pack_header(std::vector<uint8_t>& out, const SwHeader& h) {
  const size_t off = out.size();
  out.resize(off + kSwHeaderLen);
  pack_header(out.data() + off, h);
}

bool parse_header(const uint8_t* p, size_t len, SwHeader* h) {
  if (len < kSwHeaderLen || rd16(p) != kSwMagic) return false;
  const uint8_t flags = p[2];
  if (flags & static_cast<uint8_t>(~(kFlagRepair | kFlagFrame))) return false;
  h->repair = (flags & kFlagRepair) != 0;
  h->frame = (flags & kFlagFrame) != 0;
  h->symbol_size = rd16(p + 3);
  h->seq = rd32(p + 5);
  h->window_len = p[9];
  h->repair_key = rd32(p + 10);
  if (h->repair || h->frame) {
    if (h->window_len == 0) return false;
  } else {
    if (h->window_len != 0 || h->repair_key != 0) return false;
  }
  return true;
}

void repair_coeffs(uint32_t repair_key, int window_len, uint8_t* out) {
  uint64_t s = repair_key;
  for (int i = 0; i < window_len; ++i)
    out[i] = static_cast<uint8_t>((splitmix64(s) & 0xFF) % 255 + 1);
}

}  // namespace mabur::sw
