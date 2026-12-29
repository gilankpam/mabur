#pragma once
#include <array>

#include "mabur/uep_encoder.h"

namespace mabur {

// Video packets carry 1, 2 or 4 FEC blocks. Each block size keeps the radio
// packet at 1405 bytes, so the count alone fixes the size, and the size a
// packet's SBI header announces gives the count back.
// blocks must be 1, 2 or 4: any other count is not checked here.
constexpr int video_symbol_size(int blocks) {
  return blocks == 1 ? 1376 : blocks == 2 ? 680 : 332;
}

// block_payload is the SBI header's: sliding-window header plus symbol.
// 0 = not a video block size.
constexpr int video_blocks_for(int block_payload) {
  for (int blocks : {1, 2, 4})
    if (block_payload == static_cast<int>(sw::kSwHeaderLen) + video_symbol_size(blocks))
      return blocks;
  return 0;
}

inline std::array<UepLayerCfg, 2> video_layers(int blocks, double overhead) {
  const UepLayerCfg layer{SwConfig{video_symbol_size(blocks), kFrameWindowCap, overhead}, blocks};
  return {layer, layer};
}

}  // namespace mabur
