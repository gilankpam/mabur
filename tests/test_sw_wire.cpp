#include <cstdint>
#include <vector>

#include "mabur/sw_wire.h"
#include "mtest.h"

using namespace mabur;

TEST(header_roundtrip_source) {
  sw::SwHeader h;
  h.repair = false; h.symbol_size = 164; h.seq = 0xDEADBEEF;
  h.window_len = 0; h.repair_key = 0;
  std::vector<uint8_t> buf;
  sw::pack_header(buf, h);
  CHECK(buf.size() == sw::kSwHeaderLen);
  sw::SwHeader g;
  CHECK(sw::parse_header(buf.data(), buf.size(), &g));
  CHECK(!g.repair);
  CHECK(g.symbol_size == 164);
  CHECK(g.seq == 0xDEADBEEF);
  CHECK(g.window_len == 0);
  CHECK(g.repair_key == 0);
}

TEST(header_roundtrip_repair) {
  sw::SwHeader h;
  h.repair = true; h.symbol_size = 64; h.seq = 1000;
  h.window_len = 128; h.repair_key = 42;
  std::vector<uint8_t> buf;
  sw::pack_header(buf, h);
  sw::SwHeader g;
  CHECK(sw::parse_header(buf.data(), buf.size(), &g));
  CHECK(g.repair);
  CHECK(g.window_len == 128);
  CHECK(g.repair_key == 42);
}

TEST(header_rejects_garbage) {
  sw::SwHeader h;
  h.repair = true; h.symbol_size = 64; h.seq = 7; h.window_len = 3; h.repair_key = 9;
  std::vector<uint8_t> buf;
  sw::pack_header(buf, h);
  sw::SwHeader g;
  CHECK(!sw::parse_header(buf.data(), sw::kSwHeaderLen - 1, &g));  // short
  auto bad_magic = buf; bad_magic[0] ^= 0xFF;
  CHECK(!sw::parse_header(bad_magic.data(), bad_magic.size(), &g));
  auto bad_flags = buf; bad_flags[11] = 0x81;               // unknown flag bit
  CHECK(!sw::parse_header(bad_flags.data(), bad_flags.size(), &g));
  auto zero_wl = buf; zero_wl[18] = 0;                      // repair with wl 0
  CHECK(!sw::parse_header(zero_wl.data(), zero_wl.size(), &g));
  // source with nonzero repair fields
  sw::SwHeader s; s.repair = false; s.symbol_size = 64; s.seq = 1;
  s.window_len = 0; s.repair_key = 0;
  std::vector<uint8_t> sb; sw::pack_header(sb, s);
  auto src_wl = sb; src_wl[18] = 1;
  CHECK(!sw::parse_header(src_wl.data(), src_wl.size(), &g));
  // source header with window_len==0 but repair_key!=0 (bytes 19-22) must
  // also fail — a source must carry a fully-zeroed repair_key, not just a
  // zero window_len.
  auto src_key = sb; src_key[19] = 0xEF;
  CHECK(!sw::parse_header(src_key.data(), src_key.size(), &g));
}

TEST(seal_and_verify) {
  sw::SwHeader h;
  h.sid = 1; h.symbol_size = 40; h.seq = 77;
  std::vector<uint8_t> pkt;
  sw::pack_header(pkt, h);
  for (int i = 0; i < 40; ++i) pkt.push_back(static_cast<uint8_t>(i * 7 + 1));
  sw::SwHeader g;
  CHECK(!sw::verify(pkt.data(), pkt.size(), &g));  // not sealed yet
  sw::seal(pkt.data(), pkt.size());
  REQUIRE(sw::verify(pkt.data(), pkt.size(), &g));
  CHECK(g.sid == 1);
  CHECK(!g.retx);
  CHECK(g.symbol_size == 40);
  CHECK(g.seq == 77);
  CHECK(sw::peek_sid(pkt.data(), pkt.size()) == 1);

  auto bad_sym = pkt; bad_sym[sw::kSwHeaderLen + 5] ^= 0x01;
  CHECK(!sw::verify(bad_sym.data(), bad_sym.size(), &g));
  for (size_t off = 10; off < sw::kSwHeaderLen; ++off) {
    auto bad_hdr = pkt; bad_hdr[off] ^= 0x04;
    CHECK(!sw::verify(bad_hdr.data(), bad_hdr.size(), &g));
  }
  CHECK(!sw::verify(pkt.data(), pkt.size() - 1, &g));  // cut short

  // The durations are stamped after sealing.
  auto stamped = pkt;
  sw::set_q_ms(stamped.data(), stamped.size(), 12);
  sw::set_enc_us(stamped.data(), stamped.size(), 3456);
  sw::set_air_ms(stamped.data(), stamped.size(), 78);
  REQUIRE(sw::verify(stamped.data(), stamped.size(), &g));
  CHECK(g.q_ms == 12);
  CHECK(g.enc_us == 3456);
  CHECK(g.air_ms == 78);

  // A radio may hand the packet over with bytes after it.
  auto longer = pkt; longer.insert(longer.end(), {0xDE, 0xAD, 0xBE, 0xEF});
  REQUIRE(sw::verify(longer.data(), longer.size(), &g));
  CHECK(g.symbol_size == 40);

  auto again = pkt;
  sw::mark_retx(again.data(), again.size());
  REQUIRE(sw::verify(again.data(), again.size(), &g));
  CHECK(g.retx);
  CHECK(g.sid == 1);
  CHECK(sw::peek_sid(again.data(), again.size()) == 1);
}

TEST(coeffs_deterministic_nonzero_and_key_sensitive) {
  uint8_t a[255], b[255], c[255];
  sw::repair_coeffs(7, 255, a);
  sw::repair_coeffs(7, 255, b);
  sw::repair_coeffs(8, 255, c);
  int diff = 0;
  for (int i = 0; i < 255; ++i) {
    CHECK(a[i] >= 1);
    CHECK(a[i] == b[i]);
    if (a[i] != c[i]) ++diff;
  }
  CHECK(diff > 200);  // different keys give (almost entirely) different vectors
}

MTEST_MAIN
