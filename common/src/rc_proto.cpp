#include "mabur/rc_proto.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include "mabur/crc16.h"
#include "mabur/siphash.h"

namespace mabur::rc {
namespace {

template <typename T, typename V>
T saturate(V v) {
  constexpr V lo = static_cast<V>(std::numeric_limits<T>::min());
  constexpr V hi = static_cast<V>(std::numeric_limits<T>::max());
  if (v < lo) return std::numeric_limits<T>::min();
  if (v > hi) return std::numeric_limits<T>::max();
  return static_cast<T>(v);
}

void put16(std::vector<uint8_t>& out, uint16_t v) {
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}

void put32(std::vector<uint8_t>& out, uint32_t v) {
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}

uint16_t get16(const uint8_t* buf, size_t off) {
  return static_cast<uint16_t>(buf[off] | (static_cast<uint16_t>(buf[off + 1]) << 8));
}

uint32_t get32(const uint8_t* buf, size_t off) {
  return static_cast<uint32_t>(buf[off]) | (static_cast<uint32_t>(buf[off + 1]) << 8) |
         (static_cast<uint32_t>(buf[off + 2]) << 16) | (static_cast<uint32_t>(buf[off + 3]) << 24);
}

void put64(std::vector<uint8_t>& out, uint64_t v) {
  put32(out, static_cast<uint32_t>(v & 0xFFFFFFFFu));
  put32(out, static_cast<uint32_t>(v >> 32));
}

uint64_t get64(const uint8_t* buf, size_t off) {
  return static_cast<uint64_t>(get32(buf, off)) |
         (static_cast<uint64_t>(get32(buf, off + 4)) << 32);
}

void put_crc(std::vector<uint8_t>& body) {
  uint16_t crc = crc16_ccitt(body.data(), body.size());
  put16(body, crc);
}

// Writes the 8-byte SipHash tag for a tagged frame (FROZEN construction):
// keyed MAC over `body` so far (the frame's bytes up to but not including
// the tag) concatenated with ctx's three u32s, which are hashed in but
// never sent (TagCtx doc comment).
void put_tag(std::vector<uint8_t>& body, const LinkKey& key, const TagCtx& ctx) {
  std::vector<uint8_t> m(body);
  put32(m, ctx.vrx_nonce);
  put32(m, ctx.vtx_nonce);
  put32(m, ctx.seq32);
  put64(body, siphash24(key, m.data(), m.size()));
}

constexpr size_t RCF_HEAD_LEN = 17;  // RC_VERSION 16: +snr_off (15)
// DISC_LEN / DISC_ACK_LEN: the frozen bytes before the tag.
constexpr size_t DISC_LEN = 10;
constexpr size_t DISC_ACK_LEN = 16;
constexpr size_t TELEM_LEN = 58;

// magic(2) | ver | type | flags | counter(4) | sid | n | n * (first_seq(4) bitmap(4))
constexpr size_t kNackFixedLen = 5 + 4 + 1 + 1;  // 11, INCLUDES the n byte at [10]
constexpr size_t kNackEntryLen = 8;

}  // namespace

std::vector<uint8_t> pack_rcf(const Rcf& r, const LinkKey& key, const TagCtx& ctx) {
  std::vector<uint8_t> body;
  body.reserve(RCF_HEAD_LEN + kTagLen + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(T_RCF);
  body.push_back(0);  // flags: nothing
  put16(body, r.seq);
  body.push_back(r.profile);
  body.push_back(overhead_to_x100(r.fec_overhead_base));
  body.push_back(overhead_to_x100(r.fec_overhead_enh));
  body.push_back(r.probe_profile);
  body.push_back(r.hop_ch);
  body.push_back(r.hop_epoch);
  body.push_back(r.rec);
  body.push_back(r.idr_epoch);
  put16(body, static_cast<uint16_t>(r.snr_off));
  put_tag(body, key, ctx);
  put_crc(body);
  return body;
}

std::optional<Rcf> parse_rcf(const uint8_t* buf, size_t len) {
  if (len < RCF_HEAD_LEN + kTagLen + 2) return std::nullopt;
  if (get16(buf, 0) != RC_MAGIC || buf[2] != RC_VERSION || buf[3] != T_RCF)
    return std::nullopt;
  if (get16(buf, RCF_HEAD_LEN + kTagLen) != crc16_ccitt(buf, RCF_HEAD_LEN + kTagLen))
    return std::nullopt;
  Rcf r;
  r.seq = get16(buf, 5);
  r.profile = buf[7];
  r.fec_overhead_base = buf[8] / 100.0;
  r.fec_overhead_enh = buf[9] / 100.0;
  r.probe_profile = buf[10];
  r.hop_ch = buf[11];
  r.hop_epoch = buf[12];
  r.rec = buf[13];
  r.idr_epoch = buf[14];
  r.snr_off = static_cast<int16_t>(get16(buf, 15));
  return r;
}

std::vector<uint8_t> pack_disc(const Disc& d, const LinkKey& key) {
  std::vector<uint8_t> body;
  body.reserve(DISC_LEN + kTagLen + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(T_DISC);
  put32(body, d.vrx_nonce);
  put16(body, d.seq);
  put_tag(body, key, TagCtx{});  // ctx all-zero: pre-rendezvous, no nonces/seq yet
  put_crc(body);
  return body;
}

// Frozen: the version byte is never read.
std::optional<Disc> parse_disc(const uint8_t* buf, size_t len) {
  if (len < DISC_LEN + kTagLen + 2) return std::nullopt;
  if (get16(buf, 0) != RC_MAGIC || buf[3] != T_DISC) return std::nullopt;
  if (get16(buf, DISC_LEN + kTagLen) != crc16_ccitt(buf, DISC_LEN + kTagLen)) return std::nullopt;
  Disc d;
  d.vrx_nonce = get32(buf, 4);
  d.seq = get16(buf, 8);
  return d;
}

std::vector<uint8_t> pack_disc_ack(const DiscAck& a, const LinkKey& key) {
  std::vector<uint8_t> body;
  body.reserve(DISC_ACK_LEN + kTagLen + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(T_DISC_ACK);
  put32(body, a.vrx_nonce);
  put32(body, a.vtx_nonce);
  body.push_back(a.flags);
  body.push_back(a.channel);
  put16(body, a.seq);
  if (a.flags & kAckKeyMismatch)
    body.insert(body.end(), kTagLen, 0);  // the DISC failed under our key: nothing to tag with
  else
    put_tag(body, key, TagCtx{});
  put_crc(body);
  return body;
}

// Frozen: the version byte is reported, never checked.
std::optional<DiscAck> parse_disc_ack(const uint8_t* buf, size_t len) {
  if (len < DISC_ACK_LEN + kTagLen + 2) return std::nullopt;
  if (get16(buf, 0) != RC_MAGIC || buf[3] != T_DISC_ACK) return std::nullopt;
  if (get16(buf, DISC_ACK_LEN + kTagLen) != crc16_ccitt(buf, DISC_ACK_LEN + kTagLen))
    return std::nullopt;
  DiscAck a;
  a.version = buf[2];
  a.vrx_nonce = get32(buf, 4);
  a.vtx_nonce = get32(buf, 8);
  a.flags = buf[12];
  a.channel = buf[13];
  a.seq = get16(buf, 14);
  return a;
}

std::vector<uint8_t> pack_telem(const Telem& t) {
  std::vector<uint8_t> body;
  body.reserve(TELEM_LEN + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(T_TELEM);
  body.push_back(t.flags);
  put16(body, t.tlm_seq);
  body.push_back(t.state);
  put16(body, t.rcf_age_ms);
  put16(body, t.rcf_seq_echo);
  put64(body, t.pts_at_build);
  put32(body, t.rcf_rx);
  put16(body, t.cmd_kbps);
  put32(body, t.txq_drops);
  put16(body, t.txq_wait_max_ms);
  put16(body, t.usb_fail);
  body.push_back(t.up_rssi[0]);
  body.push_back(t.up_rssi[1]);
  body.push_back(static_cast<uint8_t>(t.up_snr[0]));
  body.push_back(static_cast<uint8_t>(t.up_snr[1]));
  body.push_back(static_cast<uint8_t>(t.soc_temp_c));
  put16(body, t.cpu_busy_x100);
  put16(body, t.rx_own);
  put16(body, t.rx_foreign);
  put16(body, t.rx_crcfail);
  body.push_back(t.rec_status);
  put16(body, t.nack_rx);
  put16(body, t.retx_syms);
  put16(body, t.retx_refused);
  put16(body, t.chip_caps);
  body.push_back(t.width);
  body.push_back(t.igi_floor);

  put_crc(body);
  return body;
}

std::optional<Telem> parse_telem(const uint8_t* buf, size_t len) {
  if (len < TELEM_LEN + 2) return std::nullopt;
  uint16_t magic = get16(buf, 0);
  uint8_t ver = buf[2];
  uint8_t type = buf[3];
  if (magic != RC_MAGIC || ver != RC_VERSION || type != T_TELEM) return std::nullopt;

  uint16_t crc = get16(buf, TELEM_LEN);
  if (crc != crc16_ccitt(buf, TELEM_LEN)) return std::nullopt;

  Telem t;
  t.flags = buf[4];
  t.tlm_seq = get16(buf, 5);
  t.state = buf[7];
  t.rcf_age_ms = get16(buf, 8);
  t.rcf_seq_echo = get16(buf, 10);
  t.pts_at_build = get64(buf, 12);
  t.rcf_rx = get32(buf, 20);
  t.cmd_kbps = get16(buf, 24);
  t.txq_drops = get32(buf, 26);
  t.txq_wait_max_ms = get16(buf, 30);
  t.usb_fail = get16(buf, 32);
  t.up_rssi[0] = buf[34];
  t.up_rssi[1] = buf[35];
  t.up_snr[0] = static_cast<int8_t>(buf[36]);
  t.up_snr[1] = static_cast<int8_t>(buf[37]);
  t.soc_temp_c = static_cast<int8_t>(buf[38]);
  t.cpu_busy_x100 = get16(buf, 39);
  t.rx_own = get16(buf, 41);
  t.rx_foreign = get16(buf, 43);
  t.rx_crcfail = get16(buf, 45);
  t.rec_status = buf[47];
  t.nack_rx = get16(buf, 48);
  t.retx_syms = get16(buf, 50);
  t.retx_refused = get16(buf, 52);
  t.chip_caps = get16(buf, 54);
  t.width = buf[56];
  t.igi_floor = buf[57];
  return t;
}

int frame_type(const uint8_t* buf, size_t len) {
  if (len < 4) return -1;
  uint16_t magic = get16(buf, 0);
  uint8_t ver = buf[2];
  if (magic != RC_MAGIC || ver != RC_VERSION) return -1;
  return buf[3];
}

int frozen_type(const uint8_t* buf, size_t len) {
  if (len < 4 || get16(buf, 0) != RC_MAGIC) return -1;
  switch (buf[3]) {
    case T_DISC: case T_DISC_ACK: case T_MAV: case T_MAV_UP: return buf[3];
    default: return -1;
  }
}

bool is_foreign_rc_version(const uint8_t* buf, size_t len) {
  // Same 4-byte minimum as frame_type(): below it there is no frame to talk
  // about, so a truncated body is never reported as a version mismatch.
  if (len < 4) return false;
  return get16(buf, 0) == RC_MAGIC && buf[2] != RC_VERSION;
}

std::vector<uint8_t> pack_nack(const Nack& n, const LinkKey& key, const TagCtx& ctx) {
  std::vector<uint8_t> body;
  const uint8_t cnt = static_cast<uint8_t>(std::min<int>(n.n, kMaxNackEntries));
  body.reserve(kNackFixedLen + cnt * kNackEntryLen + kTagLen + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(T_NACK);
  body.push_back(n.flags);
  put32(body, n.counter);
  body.push_back(n.sid);
  body.push_back(cnt);
  for (uint8_t i = 0; i < cnt; ++i) {
    put32(body, n.e[i].first_seq);
    put32(body, n.e[i].bitmap | 1u);
  }
  put_tag(body, key, ctx);
  put_crc(body);
  return body;
}

std::optional<Nack> parse_nack(const uint8_t* buf, size_t len) {
  if (len < kNackFixedLen) return std::nullopt;
  if (get16(buf, 0) != RC_MAGIC || buf[2] != RC_VERSION || buf[3] != T_NACK) return std::nullopt;
  const uint8_t cnt = buf[kNackFixedLen - 1];
  if (cnt == 0 || cnt > kMaxNackEntries) return std::nullopt;
  const size_t plen = kNackFixedLen + cnt * kNackEntryLen + kTagLen;
  if (len < plen + 2) return std::nullopt;
  if (get16(buf, plen) != crc16_ccitt(buf, plen)) return std::nullopt;
  Nack n;
  n.flags = buf[4];
  n.counter = get32(buf, 5);
  n.sid = buf[9];
  n.n = cnt;
  for (uint8_t i = 0; i < cnt; ++i) {
    const size_t o = kNackFixedLen + i * kNackEntryLen;
    n.e[i].first_seq = get32(buf, o);
    n.e[i].bitmap = get32(buf, o + 4);
  }
  return n;
}

std::vector<uint8_t> pack_mav(const Mav& m, const LinkKey& key, const TagCtx& ctx) {
  assert(m.payload.size() <= kMavMaxPayload);
  assert(m.type == T_MAV || m.type == T_MAV_UP);
  const uint16_t plen = static_cast<uint16_t>(m.payload.size());
  std::vector<uint8_t> body;
  body.reserve(kMavFixedLen + plen + kTagLen + 2);
  put16(body, RC_MAGIC);
  body.push_back(RC_VERSION);
  body.push_back(m.type);
  put32(body, m.counter);
  put16(body, plen);
  body.insert(body.end(), m.payload.begin(), m.payload.end());
  put_tag(body, key, ctx);
  put_crc(body);
  return body;
}

// Frozen: the version byte is never read.
std::optional<Mav> parse_mav(const uint8_t* buf, size_t len) {
  if (len < kMavFixedLen) return std::nullopt;
  if (get16(buf, 0) != RC_MAGIC || (buf[3] != T_MAV && buf[3] != T_MAV_UP)) return std::nullopt;
  const uint16_t payload_len = get16(buf, 8);
  if (payload_len > kMavMaxPayload) return std::nullopt;
  const size_t plen = kMavFixedLen + payload_len + kTagLen;
  if (len < plen + 2) return std::nullopt;
  if (get16(buf, plen) != crc16_ccitt(buf, plen)) return std::nullopt;
  Mav m;
  m.type = buf[3];
  m.counter = get32(buf, 4);
  m.payload.assign(buf + kMavFixedLen, buf + kMavFixedLen + payload_len);
  return m;
}

bool verify_control(const uint8_t* buf, size_t len, const LinkKey& key, const TagCtx& ctx) {
  // The tag sits at the frame's STRUCTURAL end, never at len - 10: on
  // hardware the drone's body still carries devourer's trailing 4-byte
  // 802.11 FCS (Packet.Data, fcs_present), so anything past the CRC is
  // ignored -- exactly as parse_* already ignore it.
  size_t tag_at = 0;
  const int frozen = frozen_type(buf, len);
  switch (frozen >= 0 ? frozen : frame_type(buf, len)) {
    case T_DISC: tag_at = DISC_LEN; break;
    case T_DISC_ACK: tag_at = DISC_ACK_LEN; break;
    case T_RCF: tag_at = RCF_HEAD_LEN; break;
    case T_NACK: {
      if (len < kNackFixedLen) return false;
      const uint8_t n = buf[kNackFixedLen - 1];
      if (n == 0 || n > kMaxNackEntries) return false;
      tag_at = kNackFixedLen + static_cast<size_t>(n) * kNackEntryLen;
      break;
    }
    case T_MAV:
    case T_MAV_UP: {
      if (len < kMavFixedLen) return false;
      const uint16_t len16 = get16(buf, 8);
      if (len16 > kMavMaxPayload) return false;
      tag_at = kMavFixedLen + len16;
      break;
    }
    default: return false;
  }
  if (len < tag_at + kTagLen + 2) return false;
  std::vector<uint8_t> m(buf, buf + tag_at);
  put32(m, ctx.vrx_nonce);
  put32(m, ctx.vtx_nonce);
  put32(m, ctx.seq32);
  const uint64_t want = siphash24(key, m.data(), m.size());
  const uint64_t got = get64(buf, tag_at);
  return ((want ^ got) == 0);   // single 64-bit compare: no early-out on partial match
}

uint8_t overhead_to_x100(double ov) {
  double n = std::round(std::clamp(ov, 0.05, 2.0) * 100.0);
  return static_cast<uint8_t>(n);
}

}  // namespace mabur::rc
