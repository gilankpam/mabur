#include "mabur/msp_status.h"

namespace mabur {

std::optional<bool> msp_status_armed(const MspMessage& m) {
  if (m.cmd != MSP_CMD_STATUS || m.payload.size() < 11) return std::nullopt;
  const uint32_t flags = static_cast<uint32_t>(m.payload[6]) |
                         (static_cast<uint32_t>(m.payload[7]) << 8) |
                         (static_cast<uint32_t>(m.payload[8]) << 16) |
                         (static_cast<uint32_t>(m.payload[9]) << 24);
  return (flags & 1u) != 0;
}

std::optional<std::array<char, 4>> msp_fc_variant(const MspMessage& m) {
  if (m.cmd != MSP_CMD_FC_VARIANT || m.payload.size() < 4) return std::nullopt;
  std::array<char, 4> out{};
  for (size_t i = 0; i < 4; ++i) {
    const uint8_t ch = m.payload[i];
    if (ch < 0x20 || ch > 0x7E) return std::nullopt;
    out[i] = static_cast<char>(ch);
  }
  return out;
}

void msp_append_status_request(std::vector<uint8_t>& out) {
  msp_append_message(out, MSP_CMD_STATUS, nullptr, 0);
}

void msp_append_fc_variant_request(std::vector<uint8_t>& out) {
  msp_append_message(out, MSP_CMD_FC_VARIANT, nullptr, 0);
}

}  // namespace mabur
