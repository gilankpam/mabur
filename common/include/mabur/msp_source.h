#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include "mabur/msp_dp.h"
#include "mabur/sbi.h"
#include "mabur/sw_encoder.h"

namespace mabur {

struct MspSourceCfg {
  double update_rate_hz = 1.0;
  int symbol_size = 1312;
  int window = 16;
  double overhead = 1.0;
};

// Drone-side MSP OSD source: parses the FC MSP DisplayPort byte stream,
// maintains a screen buffer, and at most update_rate_hz forwards a full-screen
// keyframe snapshot as SBI-framed sliding-window-FEC bodies (stream_id =
// kMspStreamId). Each emitted body is one air frame (blocks_per_body = 1, so a
// source and its repair land in separate frames for erasure diversity); inject
// at the robust control modulation. Single-threaded (the serial thread).
class MspSource {
 public:
  using EmitFn = std::function<void(const uint8_t* body, size_t len)>;

  MspSource(const MspSourceCfg& cfg, EmitFn emit, uint32_t initial_seq = 0);

  void on_serial_bytes(const uint8_t* p, size_t n, uint64_t now_ms);

  // Optional observer for EVERY parsed MSP message (any cmd), invoked on
  // the serial thread before the DisplayPort screen model sees it. The
  // drone's arm-state poll hangs its MSP_STATUS decoder here
  // (mabur/msp_status.h); DisplayPort handling is unchanged whether or not
  // a hook is installed.
  using MessageHook = std::function<void(const MspMessage&)>;
  void set_message_hook(MessageHook h) { hook_ = std::move(h); }

  // Optional observer for every completed DisplayPort screen (DRAW_SCREEN),
  // invoked on the serial thread BEFORE the RF update_rate_hz gate so
  // onboard recorders capture the full FC OSD cadence.
  using ScreenHook = std::function<void(const MspScreen&, uint64_t now_ms)>;
  void set_screen_hook(ScreenHook h) { screen_hook_ = std::move(h); }

  uint64_t snapshots_sent() const { return snapshots_sent_; }
  uint64_t snapshots_gated() const { return snapshots_gated_; }
  uint64_t truncated() const { return truncated_; }

 private:
  void forward_snapshot(uint64_t now_ms);

  MspSourceCfg cfg_;
  EmitFn emit_;
  MspParser parser_;
  MspScreen screen_;
  SwEncoder enc_;
  SbiPacker packer_;
  uint64_t last_forward_ms_ = 0;
  bool have_forwarded_ = false;
  uint64_t snapshots_sent_ = 0, snapshots_gated_ = 0, truncated_ = 0;
  MessageHook hook_;
  ScreenHook screen_hook_;
};

}  // namespace mabur
