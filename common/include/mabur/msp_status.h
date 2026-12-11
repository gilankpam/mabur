#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <vector>
#include "mabur/msp_dp.h"

namespace mabur {

// MSP v1 command 2, MSP_FC_VARIANT (Betaflight, INAV, ArduPilot, KISS).
// Payload is 4 ASCII identifier bytes (e.g. "BTFL", "INAV", "ARDU").
constexpr uint8_t MSP_CMD_FC_VARIANT = 2;

// MSP v1 command 101, MSP_STATUS (Betaflight and iNav). Payload layout:
//   u16 cycleTime, u16 i2cErrors, u16 sensors, u32 flightModeFlags,
//   u8 profile, ... (27 bytes on the bench FC). BOXARM is bit 0 of
//   flightModeFlags in both firmwares. Only the flags word is read.
constexpr uint8_t MSP_CMD_STATUS = 101;

// True/false = the FC's arm state from a well-formed MSP_STATUS reply;
// nullopt for any other command or a payload too short to carry the
// flags word (< 11 bytes). Never throws.
std::optional<bool> msp_status_armed(const MspMessage& m);

// 4-byte FC identifier from a well-formed MSP_FC_VARIANT reply; nullopt
// for any other command, fewer than 4 bytes, or non-printable bytes.
std::optional<std::array<char, 4>> msp_fc_variant(const MspMessage& m);

// Appends the 6-byte MSP_STATUS request ($M< size 0, cmd 101, checksum)
// that makes the FC answer with the frame above. The OSD UART is full
// duplex; the DisplayPort push keeps streaming around it (spike-verified).
void msp_append_status_request(std::vector<uint8_t>& out);

// Appends the 6-byte MSP_FC_VARIANT request ($M< size 0, cmd 2, checksum).
void msp_append_fc_variant_request(std::vector<uint8_t>& out);

}  // namespace mabur
