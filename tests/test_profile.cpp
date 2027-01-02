#include <cstdint>
#include <string>

#include "mtest.h"
#include "vectors.h"
#include "mabur/profile.h"
using namespace mabur;
using namespace mabur::rc;

namespace {
PhyMode mode_from_json(const std::string& s) {
  return s == "vht" ? PhyMode::VHT : PhyMode::HT;
}
}  // namespace

TEST(profile_byte_encode_decode_matches_vectors) {
  auto j = mtest::load_json(std::string(MABUR_VECTOR_DIR) + "/profile.json");
  for (auto& c : j["profiles"]) {
    PhyMode mode = mode_from_json(c["mode"].get<std::string>());
    uint8_t mcs = c["mcs"].get<uint8_t>();
    uint8_t bw = c["bw"].get<uint8_t>();
    uint8_t expect_byte = c["byte"].get<uint8_t>();

    uint8_t byte = encode_profile(mode, mcs, bw);
    CHECK(byte == expect_byte);

    PhyMode dmode;
    uint8_t dmcs, dbw;
    decode_profile(byte, dmode, dmcs, dbw);
    CHECK(dmode == mode);
    CHECK(dmcs == mcs);
    CHECK(dbw == bw);
  }
}

TEST(decode_profile_clamps_mcs) {
  // HT: mcs bits go up to 15 (bits[3:0]), clamp to 7.
  PhyMode mode;
  uint8_t mcs, bw;
  decode_profile(0x0F, mode, mcs, bw);  // ht, mcs=15, bw code 0 (20)
  CHECK(mode == PhyMode::HT);
  CHECK(mcs == 7);
  CHECK(bw == 20);

  // VHT: bit6 set, mcs=15 clamp to 8.
  decode_profile(0x4F, mode, mcs, bw);
  CHECK(mode == PhyMode::VHT);
  CHECK(mcs == 8);
  CHECK(bw == 20);
}

TEST(phy_rate_mbps_matches_vectors) {
  auto j = mtest::load_json(std::string(MABUR_VECTOR_DIR) + "/profile.json");
  for (auto& c : j["rates"]) {
    LayerTxSpec s;
    s.mode = mode_from_json(c["mode"].get<std::string>());
    s.mcs = c["mcs"].get<uint8_t>();
    s.bw = c["bw"].get<uint8_t>();
    s.sgi = c["sgi"].get<bool>();
    double expect = c["mbps"].get<double>();
    double got = phy_rate_mbps(s);
    CHECK(got > expect - 1e-9 && got < expect + 1e-9);
  }
}

TEST(ladder_from_applies_same_rate) {
  // Same-rate ruling: both slots ride the scored mcs (no rate split).
  auto l5 = rc::ladder_from(rc::PhyMode::HT, 5, 20);
  CHECK(l5[0].mcs == 5);   // base
  CHECK(l5[1].mcs == 5);   // enh
  CHECK(l5[0].ldpc && l5[0].stbc && l5[1].ldpc && l5[1].stbc);
  auto l0 = rc::ladder_from(rc::PhyMode::HT, 0, 20);
  CHECK(l0[0].mcs == 0);   // clamp: streams equal at the floor
  CHECK(l0[1].mcs == 0);
}

TEST(ladder_from_sets_ldpc_stbc_on_all_rungs) {
  // LDPC+STBC on every rung by default; LDPC can be turned off by the
  // drone's radio.ldpc (see ldpc_off below).
  auto ladder = ladder_from(PhyMode::HT, 2, 20);
  // BASE
  CHECK(ladder[0].mode == PhyMode::HT);
  CHECK(ladder[0].mcs == 2);  // same-rate ruling
  CHECK(ladder[0].bw == 20);
  CHECK(ladder[0].ldpc == true);
  CHECK(ladder[0].stbc == true);
  // ENH
  CHECK(ladder[1].mode == PhyMode::HT);
  CHECK(ladder[1].mcs == 2);
  CHECK(ladder[1].bw == 20);
  CHECK(ladder[1].ldpc == true);
  CHECK(ladder[1].stbc == true);
}

TEST(ladder_from_ldpc_off_clears_ldpc_keeps_stbc) {
  // radio.ldpc = false: an RTL8821AU GS cannot decode HT-LDPC
  // (bench: 1/1000 LDPC vs 900+/1000 BCC), so the drone can fly BCC.
  auto ladder = ladder_from(PhyMode::HT, 2, 20, /*ldpc=*/false);
  for (const auto& l : ladder) {
    CHECK(l.ldpc == false);
    CHECK(l.stbc == true);
    CHECK(l.mcs == 2);
  }
}

TEST(ladder_from_clamps_at_top) {
  // HT top = 7: an out-of-range mcs clamps to 7; both slots ride it
  // (same-rate ruling).
  auto ladder = ladder_from(PhyMode::HT, 9, 20);
  CHECK(ladder[0].mcs == 7);
  CHECK(ladder[1].mcs == 7);

  // VHT top = 8: mcs=10 clamps to 8; both slots ride it.
  auto vladder = ladder_from(PhyMode::VHT, 10, 40);
  CHECK(vladder[0].mcs == 8);
  CHECK(vladder[1].mcs == 8);
}

MTEST_MAIN
