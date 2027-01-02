#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace mabur::rc {

// PHY-facing profile byte, adaptive-link ladder spec, and PHY rate tables.
// Byte-exact port of devourer's tools/precoder/rc_proto.py
// (encode_profile/decode_profile/DEFAULT_PROFILE_TABLE) and
// tools/precoder/adaptive_link.py (ladder_spec) and
// tools/precoder/energy_model.py (phy_rate_mbps rate tables). There is no
// per-seq bandwidth-probe schedule: the ladder controller never varies bw
// independently of the commanded rung, so probing alternate widths per seq
// would have no consumer.

enum class PhyMode : uint8_t { HT, VHT };

struct LayerTxSpec {
  PhyMode mode = PhyMode::HT;
  uint8_t mcs = 0;
  uint8_t bw = 20;
  bool sgi = false, ldpc = false, stbc = false;
  int8_t power_offset_db = 0;  // carried, unused in v1
};

// (mode, mcs, bw) -> wire PROFILE byte. bits[3:0]=mcs, bits[5:4]=bw code
// (20->0, 40->1, 80->2), bit6=VHT.
uint8_t encode_profile(PhyMode mode, uint8_t mcs, uint8_t bw);

// Wire PROFILE byte -> (mode, mcs, bw). mcs is clamped to 7 (HT) / 8 (VHT).
void decode_profile(uint8_t p, PhyMode& mode, uint8_t& mcs, uint8_t& bw);

// Builds the 2-slot ladder (BASE, ENH) for a (mode, scored mcs, bw)
// operating point. Both slots ride the scored mcs — same-rate, UEP is
// per-layer FEC overhead only (see the comment on the definition). Both
// slots carry STBC, and LDPC unless `ldpc` is false (drone radio.ldpc: an
// RTL8821AU GS cannot decode HT-LDPC; flags-off measured 2-3 dB weaker at
// the same MCS, so true is the default).
std::array<LayerTxSpec, 2> ladder_from(PhyMode mode, uint8_t mcs, uint8_t bw,
                                       bool ldpc = true);
// On-air PHY data rate (Mbps) for a LayerTxSpec.
double phy_rate_mbps(const LayerTxSpec& s);

}  // namespace mabur::rc
