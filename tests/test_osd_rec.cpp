#include <array>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "mabur/osd_rec.h"
#include "mtest.h"

using namespace mabur;

namespace {

std::string scratch(const char* name) { return std::string(MABUR_TEST_SCRATCH_DIR) + "/" + name; }

std::vector<uint8_t> read_bytes(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

std::string read_text(const std::string& path) {
  std::ifstream f(path);
  return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

uint32_t u32_le(const std::vector<uint8_t>& b, size_t off) {
  return static_cast<uint32_t>(b[off]) | (static_cast<uint32_t>(b[off + 1]) << 8) |
         (static_cast<uint32_t>(b[off + 2]) << 16) | (static_cast<uint32_t>(b[off + 3]) << 24);
}

uint16_t u16_le(const std::vector<uint8_t>& b, size_t off) {
  return static_cast<uint16_t>(b[off]) | (static_cast<uint16_t>(b[off + 1]) << 8);
}

MspMessage dp_msg(std::vector<uint8_t> payload) {
  MspMessage m;
  m.cmd = MSP_CMD_DISPLAYPORT;
  m.payload = std::move(payload);
  return m;
}

}  // namespace

TEST(replace_file_ext_replaces_or_appends_extension) {
  CHECK(replace_file_ext("/media/dvr/record-0001.mp4", ".osd") == "/media/dvr/record-0001.osd");
  CHECK(replace_file_ext("C:\\dir.v1\\clip.mp4", ".srt") == "C:\\dir.v1\\clip.srt");
  CHECK(replace_file_ext("/media/dvr.old/noext", ".osd") == "/media/dvr.old/noext.osd");
}

TEST(osd_file_writer_header_grid_layout_and_min_two_frames) {
  const std::string p = scratch("osd_test.osd");
  std::remove(p.c_str());

  MspScreen scr;
  // Set 60x22 canvas to verify clamping to 53x20 and page high-byte encoding.
  scr.apply(dp_msg({MSP_DP_SET_OPTIONS, 0, 3}));
  scr.apply(dp_msg({MSP_DP_DRAW_STRING, 0, 1, 0x00, 'A', ' '}));
  scr.apply(dp_msg({MSP_DP_DRAW_STRING, 19, 52, 0x01, 'Z'}));
  scr.apply(dp_msg({MSP_DP_DRAW_STRING, 20, 0, 0x00, 'X'}));   // clamped row
  scr.apply(dp_msg({MSP_DP_DRAW_STRING, 0, 53, 0x00, 'Y'}));   // clamped col
  scr.apply(dp_msg({MSP_DP_DRAW_SCREEN}));

  OsdFileWriter w;
  REQUIRE(w.open(p, "INAV"));
  REQUIRE(w.write_frame(0, scr));
  w.close(true, 1500);

  const auto bytes = read_bytes(p);
  REQUIRE(bytes.size() == OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  CHECK((std::string(bytes.begin(), bytes.begin() + 4) == "INAV"));
  for (size_t i = 4; i < OsdFileWriter::kHeaderBytes; ++i) CHECK(bytes[i] == 0);

  const size_t f0 = OsdFileWriter::kHeaderBytes;
  const size_t f1 = f0 + OsdFileWriter::kFrameBytes;
  CHECK(u32_le(bytes, f0) == 0u);
  CHECK(u32_le(bytes, f1) == 1500u);

  // Cell (0, 1) == 'A', cell (0, 2) == normalized blank 0, cell (19, 52) == 'Z' | 0x0100.
  CHECK(u16_le(bytes, f0 + 4 + (0 * 53 + 1) * 2) == static_cast<uint16_t>('A'));
  CHECK(u16_le(bytes, f0 + 4 + (0 * 53 + 2) * 2) == 0u);
  CHECK(u16_le(bytes, f0 + 4 + (19 * 53 + 52) * 2) == static_cast<uint16_t>('Z' | 0x0100));
  CHECK(u16_le(bytes, f1 + 4 + (19 * 53 + 52) * 2) == static_cast<uint16_t>('Z' | 0x0100));
}

TEST(srt_file_writer_formats_cues_and_flushes_pending_on_close) {
  const std::string p = scratch("osd_test.srt");
  std::remove(p.c_str());

  SrtFileWriter srt;
  REQUIRE(srt.open(p));
  CHECK(srt.update(0, "CH:149 MCS:5/40"));
  CHECK(srt.update(500, "CH:149 MCS:5/40"));   // unchanged < 1000 ms: coalesce
  CHECK(srt.update(1000, "CH:149 MCS:5/40"));  // >= 1000 ms: flush cue 1
  CHECK(srt.update(1250, "CH:149 MCS:4/40"));  // changed: flush cue 2
  srt.close(true, 2500);

  const std::string txt = read_text(p);
  const std::string want =
      "1\n00:00:00,000 --> 00:00:01,000\nCH:149 MCS:5/40\n\n"
      "2\n00:00:01,000 --> 00:00:01,250\nCH:149 MCS:5/40\n\n"
      "3\n00:00:01,250 --> 00:00:02,500\nCH:149 MCS:4/40\n\n";
  CHECK(txt == want);
}

TEST(gs_srt_formatter_builds_clean_line) {
  GsSrtFields f;
  f.channel = 149;
  f.mcs = 5;
  f.bw = 40;
  f.air_pct = 62.0;
  f.rssi_dbm = {-70.0, -72.0};
  f.snr_db = {22.0, 20.0};
  f.soc_temp_c = 41;
  f.uplink_pct = 95;
  f.mbps = 8.1;
  f.vid_w = 1280;
  f.vid_h = 720;
  f.fps = 60.0;
  f.jitter_ms = 5.2;
  f.lat_p50_ms = 45;
  f.lat_p99_ms = 78;
  f.pre_loss_pct = 0.3;
  f.post_loss_pct = 0.0;
  CHECK(format_gs_srt_line(f) ==
        "CH:149 MCS:5/40 Air:62% RSSI:-70/-72dBm SNR:22/20dB Temp:41C UL:95%\n"
        "Bitrate:8.1Mbps Res:720p FPS:60 Jit:5.2ms Delay:45/78ms Loss:0.3/0.0%");

  GsSrtFields flags;
  flags.channel = 144;
  flags.scan_auto = true;
  flags.mcs = 4;
  flags.rssi_dbm = {-0.2, std::nullopt};
  flags.snr_db = {std::nullopt, 18.0};
  flags.uplink_pct = 90;
  flags.uplink_dead = true;
  flags.rate_mismatch = true;
  flags.src_hz = 59.7;
  flags.panel_hz = 60.0;
  CHECK(format_gs_srt_line(flags) ==
        "CH:144(a) MCS:4/-- RSSI:0/--dBm SNR:--/18dB UL:0%\n"
        "FPS:59.7/60");

  GsSrtFields hop;
  hop.channel = 149;
  hop.scan_auto = true;
  hop.hopped = true;
  CHECK(format_gs_srt_line(hop) == "CH:149(h)");

  GsSrtFields keyBad;
  keyBad.channel = 149;
  keyBad.key_mismatch = true;
  keyBad.version_mismatch = true;
  CHECK(format_gs_srt_line(keyBad) == "CH:KEY?");

  GsSrtFields verBad;
  verBad.channel = 149;
  verBad.version_mismatch = true;
  CHECK(format_gs_srt_line(verBad) == "CH:UPD?");

  GsSrtFields empty;
  CHECK(format_gs_srt_line(empty) == "No link telemetry");
}

TEST(raw_sidecar_caches_before_open_and_handles_rolls) {
  const std::string mp4_a = scratch("sidecar_a.mp4");
  const std::string mp4_b = scratch("sidecar_b.mp4");
  std::remove(replace_file_ext(mp4_a, ".osd").c_str());
  std::remove(replace_file_ext(mp4_a, ".srt").c_str());
  std::remove(replace_file_ext(mp4_b, ".osd").c_str());
  std::remove(replace_file_ext(mp4_b, ".srt").c_str());

  RawSidecar sc;
  std::vector<uint16_t> grid(18 * 50, 0);
  grid[2 * 50 + 3] = 'B';
  sc.on_osd(18, 50, grid.data(), 100);
  sc.on_srt("CH:64 MCS:4/20", 120);

  sc.open(mp4_a, 1000);
  grid[2 * 50 + 4] = 'F';
  sc.on_osd(18, 50, grid.data(), 1500);
  sc.on_srt("CH:64 MCS:5/20", 1600);
  sc.close(2000, true);

  const auto osd_a = read_bytes(replace_file_ext(mp4_a, ".osd"));
  REQUIRE(osd_a.size() == OsdFileWriter::kHeaderBytes + 3 * OsdFileWriter::kFrameBytes);
  CHECK(u32_le(osd_a, OsdFileWriter::kHeaderBytes) == 0u);
  CHECK(u16_le(osd_a, OsdFileWriter::kHeaderBytes + 4 + (2 * 53 + 3) * 2) == 'B');
  CHECK(u32_le(osd_a, OsdFileWriter::kHeaderBytes + OsdFileWriter::kFrameBytes) == 500u);
  CHECK(u16_le(osd_a, OsdFileWriter::kHeaderBytes + OsdFileWriter::kFrameBytes + 4 + (2 * 53 + 4) * 2) == 'F');
  CHECK(u32_le(osd_a, OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes) == 1000u);

  const std::string srt_a = read_text(replace_file_ext(mp4_a, ".srt"));
  CHECK(srt_a.find("CH:64 MCS:4/20") != std::string::npos);
  CHECK(srt_a.find("CH:64 MCS:5/20") != std::string::npos);

  sc.open(mp4_b, 2000);
  sc.close(2500, true);
  const auto osd_b = read_bytes(replace_file_ext(mp4_b, ".osd"));
  REQUIRE(osd_b.size() == OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  CHECK(u16_le(osd_b, OsdFileWriter::kHeaderBytes + 4 + (2 * 53 + 4) * 2) == 'F');
}

MTEST_MAIN
