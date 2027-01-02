#pragma once
// Delivered air rate of a TX spec: nominal PHY rate × the per-MCS efficiency
// the bench measured at saturation (docs/findings/2026-09-17-bandwidth-sweep.md,
// config air_clock.efficiency_20 / efficiency_40, picked by the TX spec's bw).
// Both drone consumers of "how fast does the air drain" price off this,
// never off the nominal rate alone: RcAgent::run_bitrate_policy (so
// encoder.airtime_budget is a share of the air the link really has)
// and the air clock (so the enh shed gate and the header's air_ms
// stamp see the same pipe the policy filled).
#include <algorithm>
#include <array>

#include "config.h"
#include "mabur/frag.h"
#include "mabur/profile.h"
#include "mabur/sw_wire.h"
#include "mabur/uep_encoder.h"

namespace mabur {

inline double delivered_mbps(const rc::LayerTxSpec& s, const AirClockCfg& c) {
  const std::array<double, 8>& eff = s.bw == 40 ? c.efficiency_40 : c.efficiency_20;
  const size_t i = s.mcs < eff.size() ? s.mcs : eff.size() - 1;
  return rc::phy_rate_mbps(s) * eff[i];
}

// Seconds one packet of `bytes` holds the air at spec `s`. The efficiency
// tables are measured with full-size packets, and what they lose against
// the nominal rate is a per-packet cost (preamble, gaps, backoff), not a
// per-byte one: a short packet pays all of it.
inline double packet_air_s(const rc::LayerTxSpec& s, double bytes, const AirClockCfg& c) {
  const double full = kVideoSymbolSize + static_cast<double>(sw::kSwHeaderLen);
  const double nominal = rc::phy_rate_mbps(s);
  const double delivered = delivered_mbps(s, c);
  if (nominal <= 0.0 || delivered <= 0.0) return 0.0;
  return 8.0 * (bytes / nominal + full / delivered - full / nominal) / 1e6;
}

// The share of the air (0..) the video takes at `kbps`, as the sender
// really spends it: each frame cut into equal-size packets, its repair
// count rounded up, every packet with its header and per-packet cost, and
// one probe packet after every frame at the next rate up. base_share is the
// base layer's share of the bytes; the two layers alternate frames.
// min_repairs is the floor on a frame's repair count (SwConfig::min_repairs).
inline double video_air_share(double kbps, const rc::LayerTxSpec& base,
                              const rc::LayerTxSpec& enh, double ov_base, double ov_enh,
                              int fps, double base_share, int min_repairs,
                              const AirClockCfg& c) {
  const double usable = kVideoSymbolSize - 2.0 - static_cast<double>(Fragmenter::kHdrLen);
  const double hdr = static_cast<double>(sw::kSwHeaderLen) + 2.0 + static_cast<double>(Fragmenter::kHdrLen);
  const double f = std::max(fps, 1) / 2.0;   // frames per second of each layer
  const auto layer = [&](const rc::LayerTxSpec& s, double share, double ov) {
    const double len = kbps * 125.0 * share / f;              // mean frame bytes
    // A frame of len bytes takes ceil(len / usable) packets and
    // ceil(n * ov) repairs; over frames of varying size a ceil adds half.
    const double n = std::max(1.0, len / usable + 0.5);
    const double r = ov > 0.0 ? std::max(n * ov + 0.5, static_cast<double>(min_repairs)) : 0.0;
    return f * (n + r) * packet_air_s(s, len / n + hdr, c);
  };
  rc::LayerTxSpec probe = base;
  if (probe.mcs < 7) ++probe.mcs;
  const double full = kVideoSymbolSize + static_cast<double>(sw::kSwHeaderLen);
  return layer(base, base_share, ov_base) + layer(enh, 1.0 - base_share, ov_enh) +
         2.0 * f * packet_air_s(probe, full, c);
}

// The bitrate in [lo_kbps, hi_kbps] whose video_air_share is `share`: the
// share only grows with the bitrate.
inline double bitrate_for_air_share(double share, double lo_kbps, double hi_kbps,
                                    const rc::LayerTxSpec& base, const rc::LayerTxSpec& enh,
                                    double ov_base, double ov_enh, int fps, double base_share,
                                    int min_repairs, const AirClockCfg& c) {
  const auto air = [&](double k) {
    return video_air_share(k, base, enh, ov_base, ov_enh, fps, base_share, min_repairs, c);
  };
  if (air(hi_kbps) <= share) return hi_kbps;
  if (air(lo_kbps) >= share) return lo_kbps;
  for (int i = 0; i < 24; ++i) {
    const double mid = 0.5 * (lo_kbps + hi_kbps);
    (air(mid) > share ? hi_kbps : lo_kbps) = mid;
  }
  return lo_kbps;
}

}  // namespace mabur
