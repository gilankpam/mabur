// delivered_mbps: nominal PHY rate × air_clock.efficiency_<bw>[mcs].
#include <cmath>
#include "mtest.h"
#include "air_rate.h"
using namespace mabur;

TEST(delivered_rate_is_nominal_times_mcs_efficiency_at_20) {
  AirClockCfg c;
  c.efficiency_20 = {0.93, 0.88, 0.84, 0.80, 0.76, 0.76, 0.78, 0.76};
  const auto l2 = rc::ladder_from(rc::PhyMode::HT, 2, 20);
  const auto l5 = rc::ladder_from(rc::PhyMode::HT, 5, 20);
  const double n2 = rc::phy_rate_mbps(l2[0]);
  const double n5 = rc::phy_rate_mbps(l5[1]);
  CHECK(std::abs(delivered_mbps(l2[0], c) - n2 * 0.84) < 1e-9);
  CHECK(std::abs(delivered_mbps(l5[1], c) - n5 * 0.76) < 1e-9);
}

TEST(delivered_rate_picks_the_40_table_by_spec_width) {
  AirClockCfg c;
  c.efficiency_20 = {0.93, 0.88, 0.84, 0.80, 0.76, 0.76, 0.78, 0.76};
  c.efficiency_40 = {0.77, 0.75, 0.75, 0.75, 0.74, 0.77, 0.76, 0.75};
  const auto l3_40 = rc::ladder_from(rc::PhyMode::HT, 3, 40);
  const auto l3_20 = rc::ladder_from(rc::PhyMode::HT, 3, 20);
  // HT40 mcs3 nominal 54 x 0.75 = 40.5; HT20 mcs3 nominal 26 x 0.80 = 20.8.
  CHECK(std::abs(delivered_mbps(l3_40[0], c) - 54.0 * 0.75) < 1e-9);
  CHECK(std::abs(delivered_mbps(l3_20[0], c) - 26.0 * 0.80) < 1e-9);
}

TEST(delivered_rate_ones_tables_are_nominal) {
  AirClockCfg c;
  c.efficiency_20.fill(1.0);
  c.efficiency_40.fill(1.0);
  for (uint8_t m = 0; m <= 7; ++m) {
    const auto l20 = rc::ladder_from(rc::PhyMode::HT, m, 20);
    const auto l40 = rc::ladder_from(rc::PhyMode::HT, m, 40);
    CHECK(delivered_mbps(l20[0], c) == rc::phy_rate_mbps(l20[0]));
    CHECK(delivered_mbps(l40[0], c) == rc::phy_rate_mbps(l40[0]));
  }
}


namespace {
AirClockCfg flight_tables() {
  AirClockCfg c;
  c.efficiency_20 = {0.93, 0.88, 0.84, 0.80, 0.76, 0.76, 0.78, 0.76};
  c.efficiency_40 = {0.77, 0.75, 0.75, 0.75, 0.74, 0.77, 0.76, 0.75};
  return c;
}
double solve(uint8_t mcs, int fps, const AirClockCfg& c) {
  const auto l = rc::ladder_from(rc::PhyMode::HT, mcs, 20);
  return bitrate_for_air_share(0.70, 100.0, 100000.0, l[0], l[1], 0.5, 0.25, fps, 0.6, 0, c);
}
}  // namespace

// A packet costs its bytes at the nominal rate plus what a full-size packet
// loses to the efficiency table: a full packet comes out at the delivered rate.
TEST(a_full_packet_flies_at_the_delivered_rate_and_a_short_one_pays_the_same_fixed_cost) {
  const AirClockCfg c = flight_tables();
  const auto l = rc::ladder_from(rc::PhyMode::HT, 5, 20);
  const double full = 1405.0;
  CHECK(std::abs(packet_air_s(l[0], full, c) - 8.0 * full / (52.0 * 0.76) / 1e6) < 1e-12);
  const double fixed = packet_air_s(l[0], full, c) - 8.0 * full / 52.0 / 1e6;
  CHECK(std::abs(packet_air_s(l[0], 300.0, c) - (8.0 * 300.0 / 52.0 / 1e6 + fixed)) < 1e-12);
}

// The solved bitrate fills the asked share at every rung and frame rate.
// The values are from an independent calculation of the same model.
TEST(the_solved_bitrate_fills_the_asked_share_of_the_air) {
  const AirClockCfg c = flight_tables();
  const struct { uint8_t mcs; int fps; double kbps; } want[] = {
      {0, 60, 2472}, {0, 120, 2039}, {2, 90, 7043}, {5, 60, 18628}};
  for (const auto& w : want) {
    const double k = solve(w.mcs, w.fps, c);
    CHECK(std::abs(k - w.kbps) < 2.0);
    const auto l = rc::ladder_from(rc::PhyMode::HT, w.mcs, 20);
    CHECK(std::abs(video_air_share(k, l[0], l[1], 0.5, 0.25, w.fps, 0.6, 0, c) - 0.70) < 1e-3);
  }
}

// Bytes x (1 + overhead) misses what small frames cost: the same bitrate
// takes more air at a higher frame rate, so the solved bitrate is lower.
TEST(a_higher_frame_rate_leaves_less_bitrate_at_the_same_share) {
  const AirClockCfg c = flight_tables();
  const auto l = rc::ladder_from(rc::PhyMode::HT, 0, 20);
  CHECK(video_air_share(2807, l[0], l[1], 0.5, 0.25, 120, 0.6, 0, c) >
        video_air_share(2807, l[0], l[1], 0.5, 0.25, 60, 0.6, 0, c) + 0.08);
  CHECK(solve(0, 120, c) < solve(0, 60, c));
  // The limits hold: nothing fits -> the floor, everything fits -> the cap.
  CHECK(bitrate_for_air_share(0.01, 1000.0, 20000.0, l[0], l[1], 0.5, 0.25, 60, 0.6, 0, c) == 1000.0);
  const auto top = rc::ladder_from(rc::PhyMode::HT, 7, 40);
  CHECK(bitrate_for_air_share(0.70, 1000.0, 20000.0, top[0], top[1], 0.5, 0.25, 60, 0.6, 0, c) == 20000.0);
}

// A floor on the repair count costs air only where frames are small: the
// same floor of 6 takes more of the bitrate at 120 fps than at 60 fps, and
// nothing where every frame already has 6 repairs.
TEST(a_repair_floor_costs_bitrate_where_frames_are_small) {
  const AirClockCfg c = flight_tables();
  const auto l = rc::ladder_from(rc::PhyMode::HT, 4, 20);
  const auto at = [&](int fps, int floor) {
    return bitrate_for_air_share(0.70, 100.0, 100000.0, l[0], l[1], 0.5, 0.25, fps, 0.6, floor, c);
  };
  const double cost60 = 1.0 - at(60, 6) / at(60, 0);
  const double cost120 = 1.0 - at(120, 6) / at(120, 0);
  CHECK(cost60 > 0.0);
  CHECK(cost60 < 0.03);
  CHECK(cost120 > cost60 + 0.03);
  const auto top = rc::ladder_from(rc::PhyMode::HT, 5, 40);
  CHECK(bitrate_for_air_share(0.70, 100.0, 100000.0, top[0], top[1], 0.5, 0.25, 60, 0.6, 6, c) ==
        bitrate_for_air_share(0.70, 100.0, 100000.0, top[0], top[1], 0.5, 0.25, 60, 0.6, 0, c));
}

MTEST_MAIN
