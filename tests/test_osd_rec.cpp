#include <array>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "mabur/osd_rec.h"
#include "mabur/raw_dvr.h"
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

void append_nal(std::vector<uint8_t>& au, std::initializer_list<uint8_t> bytes) {
  au.insert(au.end(), {0, 0, 0, 1});
  au.insert(au.end(), bytes);
}

std::vector<uint8_t> test_idr_au_720(uint8_t tag) {
  std::vector<uint8_t> au;
  append_nal(au, {0x40, 0x01, 0x0c, 0x01, 0xff, 0xff});
  au.insert(au.end(), {0, 0, 1});
  const uint8_t sps[] = {0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00,
                         0x03, 0x00, 0x00, 0x03, 0x00, 0x78, 0xa0, 0x02, 0x80, 0x80, 0x2d, 0x16,
                         0x59, 0x59, 0xa4, 0x93, 0x2b, 0xc0, 0x5a, 0x02, 0x00, 0x00, 0x03, 0x00,
                         0x02, 0x00, 0x00, 0x03, 0x00, 0x78, 0x10};
  au.insert(au.end(), std::begin(sps), std::end(sps));
  append_nal(au, {0x44, 0x01, 0xc1, 0x72});
  append_nal(au, {0x26, 0x01, tag, tag});
  return au;
}

std::vector<uint8_t> test_idr_au_1080(uint8_t tag) {
  std::vector<uint8_t> au;
  append_nal(au, {0x40, 0x01, 0x0c, 0x01, 0xff, 0xff});
  au.insert(au.end(), {0, 0, 1});
  const uint8_t sps[] = {0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90, 0x00, 0x00,
                         0x03, 0x00, 0x00, 0x03, 0x00, 0x7b, 0xa0, 0x03, 0xc0, 0x80, 0x10, 0xe5,
                         0x96, 0x56, 0x69, 0x24, 0xca, 0xf0, 0x16, 0x80, 0x80, 0x00, 0x00, 0x03,
                         0x00, 0x80, 0x00, 0x00, 0x1e, 0x04};
  au.insert(au.end(), std::begin(sps), std::end(sps));
  append_nal(au, {0x44, 0x01, 0xc1, 0x72});
  append_nal(au, {0x26, 0x01, tag, tag});
  return au;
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
  REQUIRE(w.write_frame(0, scr.rows(), scr.cols(), scr.cells().data()));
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
  srt.close(2500);

  const std::string txt = read_text(p);
  const std::string want =
      "1\n00:00:00,000 --> 00:00:01,000\nCH:149 MCS:5/40\n\n"
      "2\n00:00:01,000 --> 00:00:01,250\nCH:149 MCS:5/40\n\n"
      "3\n00:00:01,250 --> 00:00:02,500\nCH:149 MCS:4/40\n\n";
  CHECK(txt == want);
}

TEST(raw_sidecar_follows_raw_dvr_start_roll_and_error) {
  const std::string mp4_a = scratch("follow_a.mp4");
  const std::string mp4_b = scratch("follow_b.mp4");
  std::remove(mp4_a.c_str());
  std::remove(mp4_b.c_str());
  std::remove(replace_file_ext(mp4_a, ".osd").c_str());
  std::remove(replace_file_ext(mp4_a, ".srt").c_str());
  std::remove(replace_file_ext(mp4_b, ".osd").c_str());
  std::remove(replace_file_ext(mp4_b, ".srt").c_str());

  RawDvr dvr;
  int next_calls = 0;
  dvr.set_next_sink([&](std::string* name) -> std::unique_ptr<DvrSink> {
    ++next_calls;
    if (next_calls == 1) {
      *name = mp4_b;
      return open_file_sink(mp4_b);
    }
    return nullptr;  // fail the second roll to drive Error
  });

  RawSidecar sc;
  std::vector<uint16_t> grid(18 * 50, 0);
  grid[1 * 50 + 2] = 'A';
  sc.on_osd(18, 50, grid.data(), 50);
  sc.on_srt("ch:149", 50);

  // Armed (WaitSync): sidecar stays closed until the first IRAP opens the MP4.
  dvr.start(mp4_a, 0, 0);
  sc.follow(dvr, 100);
  CHECK(!sc.is_open());

  const auto au720 = test_idr_au_720(1);
  dvr.feed(au720.data(), au720.size(), 0, true);
  REQUIRE(dvr.state() == RawDvr::State::Recording);
  sc.follow(dvr, 1000);
  CHECK(sc.is_open());
  CHECK(sc.mp4_path() == mp4_a);

  // Resolution change triggers roll to mp4_b; follow() closes mp4_a and opens mp4_b.
  grid[1 * 50 + 3] = 'B';
  sc.on_osd(18, 50, grid.data(), 1500);
  sc.on_srt("ch:144", 1500);
  const auto au1080 = test_idr_au_1080(2);
  dvr.feed(au1080.data(), au1080.size(), 33333, true);
  REQUIRE(dvr.state() == RawDvr::State::Recording);
  sc.follow(dvr, 2000);
  CHECK(sc.is_open());
  CHECK(sc.mp4_path() == mp4_b);

  // Second roll failure puts dvr into Error; follow() seals mp4_b sidecars.
  dvr.feed(au720.data(), au720.size(), 66666, true);
  REQUIRE(dvr.state() == RawDvr::State::Error);
  sc.follow(dvr, 3000);
  CHECK(!sc.is_open());
  dvr.stop();

  const auto osd_a = read_bytes(replace_file_ext(mp4_a, ".osd"));
  const auto osd_b = read_bytes(replace_file_ext(mp4_b, ".osd"));
  REQUIRE(osd_a.size() >= OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  REQUIRE(osd_b.size() >= OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  CHECK(u16_le(osd_a, OsdFileWriter::kHeaderBytes + 4 + (1 * 53 + 2) * 2) == 'A');
  CHECK(u16_le(osd_b, OsdFileWriter::kHeaderBytes + 4 + (1 * 53 + 3) * 2) == 'B');
  CHECK(read_text(replace_file_ext(mp4_a, ".srt")).find("ch:149") != std::string::npos);
  CHECK(read_text(replace_file_ext(mp4_b, ".srt")).find("ch:144") != std::string::npos);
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
  sc.close(2000);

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
  sc.close(2500);
  const auto osd_b = read_bytes(replace_file_ext(mp4_b, ".osd"));
  REQUIRE(osd_b.size() == OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  CHECK(u16_le(osd_b, OsdFileWriter::kHeaderBytes + 4 + (2 * 53 + 4) * 2) == 'F');
}

MTEST_MAIN
