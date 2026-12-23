#include <unistd.h>

#include <array>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "mabur/osd_rec.h"
#include "mtest.h"
#include "vtx_recorder.h"

using namespace mabur;
namespace fs = std::filesystem;

namespace {

struct FakeChannel : RecordChannel {
  int starts = 0, stops = 0, idrs = 0;
  bool ok = true;
  bool start() override { ++starts; return ok; }
  void stop() override { ++stops; }
  void request_idr() override { ++idrs; }
};

// A fake sysfs / dev / mounts tree under a fresh temp dir. `slot`, `card`,
// `mounted` switch each probe stage on.
struct Tree {
  fs::path base;
  RecorderPaths paths;
  std::string dir;
  explicit Tree(bool slot = true, bool card = true, bool mounted = true) {
    static int n = 0;
    base = fs::temp_directory_path() / ("vtxrec_" + std::to_string(::getpid()) + "_" + std::to_string(n++));
    fs::remove_all(base);
    fs::create_directories(base / "mmc_host");
    fs::create_directories(base / "dev");
    fs::create_directories(base / "card");
    dir = (base / "card").string();
    paths.mmc_host_dir = (base / "mmc_host").string();
    paths.card_dev = (base / "dev" / "mmcblk0p1").string();
    paths.mounts = (base / "mounts").string();
    if (slot) fs::create_directories(base / "mmc_host" / "mmc0");
    if (card) std::ofstream(paths.card_dev) << "";
    std::ofstream m(paths.mounts);
    m << "proc /proc proc rw 0 0\n";
    if (mounted) m << "/dev/mmcblk0p1 " << dir << " vfat rw 0 0\n";
  }
  ~Tree() { fs::remove_all(base); }
  RecordCfg cfg(int min_free_mb = 1) const {
    RecordCfg c;
    c.enable = true;
    c.dir = dir;
    c.min_free_mb = min_free_mb;
    return c;
  }
};

std::vector<uint8_t> cat(std::initializer_list<std::vector<uint8_t>> parts) {
  std::vector<uint8_t> out;
  for (auto& p : parts) out.insert(out.end(), p.begin(), p.end());
  return out;
}
const std::vector<uint8_t> kSc = {0x00, 0x00, 0x00, 0x01};
std::vector<uint8_t> nal(uint8_t type, std::vector<uint8_t> body) {
  return cat({kSc, {static_cast<uint8_t>(type << 1), 0x01}, body});
}
// Key AU with VPS/SPS/PPS so HevcParams completes (SPS layout as in
// tests/test_hevc_params.cpp: byte[2] then a 12-byte profile_tier_level).
std::vector<uint8_t> key_au() {
  return cat({nal(32, {0x0C, 0x0D, 0x0E}),
              nal(33, {0xAB, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0xFF, 0xFF}),
              nal(34, {0xCA, 0xFE}),
              nal(19, {0xAA, 0xBB, 0xCC})});
}
std::vector<uint8_t> p_au() { return nal(1, {0x01, 0x02, 0x03}); }

void feed(VtxRecorder& r, const std::vector<uint8_t>& au, uint32_t pts, bool key) {
  r.on_au(au.data(), au.size(), pts, key);
}

// The tkhd box's width and height (16.16 fixed, version 0 layout: 76 bytes
// of header fields after the box type) of the MP4 at `path`; 0x0 when the
// file holds no tkhd.
void tkhd_size(const std::string& path, uint32_t* w, uint32_t* h) {
  std::ifstream f(path, std::ios::binary);
  const std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  *w = *h = 0;
  const std::string tag = "tkhd";
  for (size_t i = 0; i + 4 + 84 <= b.size(); ++i) {
    if (std::string(b.begin() + i, b.begin() + i + 4) != tag) continue;
    auto be32 = [&](size_t at) {
      return (uint32_t(b[at]) << 24) | (uint32_t(b[at + 1]) << 16) | (uint32_t(b[at + 2]) << 8) | b[at + 3];
    };
    *w = be32(i + 4 + 76) >> 16;
    *h = be32(i + 4 + 80) >> 16;
    return;
  }
}

std::vector<uint8_t> read_file(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// Timestamp (u32 LE) of `.osd` frame i.
uint32_t osd_frame_ms(const std::vector<uint8_t>& b, size_t i) {
  const size_t at = OsdFileWriter::kHeaderBytes + i * OsdFileWriter::kFrameBytes;
  return b[at] | (uint32_t(b[at + 1]) << 8) | (uint32_t(b[at + 2]) << 16) | (uint32_t(b[at + 3]) << 24);
}

}  // namespace

TEST(rec_status_packing) {
  CHECK(pack_rec_status(RecState::Error, RecErr::LowSpace) == 0x16);
  CHECK(pack_rec_status(RecState::Recording, RecErr::None) == 0x01);
}

TEST(probe_reports_each_missing_stage_without_touching_the_channel) {
  struct Case { bool slot, card, mounted; int min_free; bool enable; RecErr want; };
  const Case cases[] = {
      {true, true, true, 1, false, RecErr::Disabled},
      {false, true, true, 1, true, RecErr::NoSlot},
      {true, false, true, 1, true, RecErr::NoCard},
      {true, true, false, 1, true, RecErr::NotMounted},
      {true, true, true, 1 << 30, true, RecErr::LowSpace},
  };
  for (const Case& c : cases) {
    Tree t(c.slot, c.card, c.mounted);
    FakeChannel ch;
    RecordCfg cfg = t.cfg(c.min_free);
    cfg.enable = c.enable;
    VtxRecorder r(cfg, ch, 1920, 1080, t.paths);
    r.request(true);
    r.service(0);
    CHECK(r.state() == RecState::Error);
    CHECK(r.err() == c.want);
    CHECK(ch.starts == 0);
  }
}

TEST(records_from_first_key_then_stops_on_off_wish) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.service(0);
  CHECK(ch.starts == 1);
  CHECK(r.state() == RecState::Off);          // armed: nothing written yet
  feed(r, p_au(), 1000, false);                // before the first IDR: skipped
  feed(r, key_au(), 17667, true);
  for (uint32_t i = 2; i < 50; ++i) feed(r, p_au(), 1000 + i * 16667, false);  // < queue_depth 64
  r.service(0);
  CHECK(r.state() == RecState::Recording);
  CHECK(r.files() == 1);
  const std::string path = r.current_path();
  CHECK(path.find("record-0000.mp4") != std::string::npos);
  r.request(false);
  r.service(0);
  CHECK(ch.stops == 1);
  CHECK(r.state() == RecState::Off);
  CHECK(r.err() == RecErr::None);
  std::ifstream f(path, std::ios::binary);
  char box[8] = {};
  f.read(box, 8);
  CHECK(std::string(box + 4, 4) == "ftyp");
  CHECK(fs::file_size(path) > 100);
}

// Final-review fix: the channel's key flag comes from the pack header
// (packNum==0 or a mis-typed first pack leaves it false). An IDR the
// flag missed must still open the file -- otherwise the recorder waits
// for a key that, at gop = fps, may never be flagged either.
TEST(an_idr_au_flagged_not_key_still_opens_a_file) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.service(0);
  feed(r, key_au(), 1000, /*key=*/false);
  for (uint32_t i = 1; i < 10; ++i) feed(r, p_au(), 1000 + i * 16667, false);
  r.service(0);
  CHECK(r.state() == RecState::Recording);
  CHECK(r.files() == 1);
  r.request(false);
  r.service(0);
}

TEST(queue_overflow_drops_then_resyncs_on_key) {
  Tree t;
  FakeChannel ch;
  RecorderLimits lim;
  lim.queue_depth = 2;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths, lim);
  r.request(true);
  r.service(0);
  feed(r, key_au(), 1000, true);
  feed(r, p_au(), 17667, false);
  feed(r, p_au(), 34334, false);   // queue full: dropped, resync armed
  feed(r, p_au(), 51001, false);   // still waiting for a key: skipped, not a drop
  CHECK(r.dropped() == 1);
  r.service(0);
  CHECK(ch.idrs == 1);             // the worker asked the channel for a fresh IDR
  feed(r, p_au(), 67668, false);   // still skipped
  feed(r, key_au(), 84335, true);  // accepted: resync done
  feed(r, p_au(), 101002, false);
  CHECK(r.dropped() == 1);
  r.service(0);
  CHECK(r.state() == RecState::Recording);
}

TEST(rotation_opens_the_next_file_on_the_next_key) {
  Tree t;
  FakeChannel ch;
  RecorderLimits lim;
  lim.rotate_bytes = 4000;         // the first file's big key AU crosses it, the second's does not
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths, lim);
  uint64_t fake_now_ms = 1000;
  r.now_ms = [&] { return fake_now_ms; };
  r.request(true);
  r.service(0);
  feed(r, cat({key_au(), std::vector<uint8_t>(5000, 0xAA)}), 1000, true);
  feed(r, p_au(), 1101000, false);  // past fragment_ms: the big fragment is written
  r.service(0);                     // file 1 opened, written, rotated
  feed(r, p_au(), 1117667, false);  // skipped: rotation re-armed need_key
  feed(r, key_au(), 1134334, true);
  fake_now_ms = 5000;
  r.service(0);                     // file 2
  CHECK(r.files() == 2);
  CHECK(fs::exists(t.dir + "/record-0000.mp4"));
  CHECK(fs::exists(t.dir + "/record-0000.osd"));
  CHECK(fs::exists(t.dir + "/record-0001.mp4"));
  CHECK(ch.idrs >= 1);

  // The second file's OSD clock starts at the second file, not the first.
  r.on_osd_screen(MspScreen{}, 5300);
  fake_now_ms = 5500;
  r.request(false);
  r.service(0);
  const auto osd = read_file(t.dir + "/record-0001.osd");
  REQUIRE(osd.size() == OsdFileWriter::kHeaderBytes + 3 * OsdFileWriter::kFrameBytes);
  CHECK(osd_frame_ms(osd, 0) == 0u);
  CHECK(osd_frame_ms(osd, 1) == 300u);
  CHECK(osd_frame_ms(osd, 2) == 500u);  // the closing frame, at the stop
}

TEST(write_error_stops_with_write_error) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.mint = [](const std::string&) { return std::string("/dev/full"); };
  r.request(true);
  r.service(0);
  feed(r, key_au(), 1000, true);
  r.service(0);
  CHECK(r.state() == RecState::Error);
  CHECK(r.err() == RecErr::WriteError);
  CHECK(ch.stops == 1);
  feed(r, key_au(), 17667, true);  // after the failure: not accepted, no crash
  r.service(0);
  CHECK(r.files() == 0);
  r.request(false);
  r.service(0);
  CHECK(r.state() == RecState::Off);
  CHECK(r.err() == RecErr::None);
}

TEST(rapid_toggles_coalesce) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.request(false);
  r.request(true);
  r.service(0);
  CHECK(ch.starts == 1);
  r.request(false);
  r.request(true);
  r.request(false);
  r.service(0);
  CHECK(ch.stops == 1);
  CHECK(ch.starts == 1);
  CHECK(r.state() == RecState::Off);
}

TEST(refused_start_retries_on_next_on_edge) {
  Tree t(/*slot=*/true, /*card=*/false, /*mounted=*/true);
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.service(0);
  CHECK(r.err() == RecErr::NoCard);
  std::ofstream(t.paths.card_dev) << "";   // card inserted
  r.request(true);                          // same wish: no retry
  r.service(0);
  CHECK(ch.starts == 0);
  r.request(false);
  r.service(0);
  r.request(true);                          // off->on: retry
  r.service(0);
  CHECK(ch.starts == 1);
  CHECK(r.err() == RecErr::None);
}

TEST(channel_missing_reports_disabled) {
  Tree t;
  FakeChannel ch;
  ch.ok = false;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.service(0);
  CHECK(r.state() == RecState::Error);
  CHECK(r.err() == RecErr::Disabled);
  feed(r, key_au(), 1000, true);           // not accepting: ignored
  r.service(0);
  CHECK(r.files() == 0);
}

TEST(length_prefixed_aus_record_without_rescanning) {
  // The drain hands over MP4-framed (length-prefixed) AUs with the key flag
  // taken from the SDK's NAL table; the recorder must mux them as-is.
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  r.request(true);
  r.service(0);
  const auto k = mabur::annexb_to_length_prefixed(key_au().data(), key_au().size());
  const auto p = mabur::annexb_to_length_prefixed(p_au().data(), p_au().size());
  r.on_au(k.data(), k.size(), 1000, true, /*prefixed=*/true);
  for (uint32_t i = 1; i < 30; ++i) r.on_au(p.data(), p.size(), 1000 + i * 16667, false, true);
  r.service(0);
  CHECK(r.state() == RecState::Recording);
  CHECK(r.files() == 1);
  const std::string path = r.current_path();
  r.request(false);
  r.service(0);
  // Same frames through the start-code path must give the same file.
  Tree t2;
  FakeChannel ch2;
  VtxRecorder r2(t2.cfg(), ch2, 1920, 1080, t2.paths);
  r2.request(true);
  r2.service(0);
  feed(r2, key_au(), 1000, true);
  for (uint32_t i = 1; i < 30; ++i) feed(r2, p_au(), 1000 + i * 16667, false);
  r2.service(0);
  const std::string path2 = r2.current_path();
  r2.request(false);
  r2.service(0);
  std::ifstream fa(path, std::ios::binary), fb(path2, std::ios::binary);
  const std::vector<char> a((std::istreambuf_iterator<char>(fa)), std::istreambuf_iterator<char>());
  const std::vector<char> b((std::istreambuf_iterator<char>(fb)), std::istreambuf_iterator<char>());
  CHECK(!a.empty());
  CHECK(a == b);
}

// A pipeline rebuild can change the link's size while the recorder object
// lives on: the next file must carry the new size, not the constructor's.
TEST(set_link_size_is_used_by_the_next_file) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1280, 720, t.paths);
  r.set_link_size(1920, 1080);
  r.request(true);
  r.service(0);
  feed(r, key_au(), 1000, true);
  for (uint32_t i = 1; i < 10; ++i) feed(r, p_au(), 1000 + i * 16667, false);
  r.service(0);
  CHECK(r.files() == 1);
  const std::string path = r.current_path();
  r.request(false);
  r.service(0);
  uint32_t w = 0, h = 0;
  tkhd_size(path, &w, &h);
  CHECK(w == 1920);
  CHECK(h == 1080);
}

// A caller about to tear the record channel down (a pipeline rebuild) waits
// for settled(): an armed recorder already reads Off before its first file,
// so the state alone cannot say the worker has stopped the channel.
TEST(settled_tracks_the_worker_acting_on_the_last_wish) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  CHECK(r.settled());
  r.request(true);
  CHECK(!r.settled());
  r.service(0);
  CHECK(r.settled());
  CHECK(r.state() == RecState::Off);  // armed, no file yet
  r.request(false);
  CHECK(!r.settled());
  r.service(0);
  CHECK(r.settled());
  CHECK(ch.stops == 1);
  r.request(false);                   // same wish: nothing to act on
  CHECK(r.settled());
}

// A parameter set can turn [record] on or off while the recorder lives on:
// the next start probes the config set_config last handed it.
TEST(set_config_enables_and_disables_the_next_start) {
  Tree t;
  FakeChannel ch;
  RecordCfg off = t.cfg();
  off.enable = false;
  VtxRecorder r(off, ch, 1920, 1080, t.paths);
  r.set_config(t.cfg());
  r.request(true);
  r.service(0);
  CHECK(ch.starts == 1);
  feed(r, key_au(), 1000, true);
  for (uint32_t i = 1; i < 10; ++i) feed(r, p_au(), 1000 + i * 16667, false);
  r.service(0);
  CHECK(r.state() == RecState::Recording);
  CHECK(r.files() == 1);
  r.request(false);
  r.service(0);
  CHECK(r.state() == RecState::Off);

  r.set_config(off);
  r.request(true);
  r.service(0);
  CHECK(r.state() == RecState::Error);
  CHECK(r.err() == RecErr::Disabled);
  CHECK(ch.starts == 1);
}

TEST(records_companion_osd_file_from_cached_and_live_screens) {
  Tree t;
  FakeChannel ch;
  VtxRecorder r(t.cfg(), ch, 1920, 1080, t.paths);
  uint64_t fake_now_ms = 1000;
  r.now_ms = [&] { return fake_now_ms; };
  r.set_fc_variant({'B', 'T', 'F', 'L'});

  MspScreen scr;
  MspMessage msg;
  msg.cmd = MSP_CMD_DISPLAYPORT;
  msg.payload = {MSP_DP_DRAW_STRING, 1, 2, 0, 'O', 'S', 'D', '1'};
  scr.apply(msg);
  msg.payload = {MSP_DP_DRAW_SCREEN};
  scr.apply(msg);
  r.on_osd_screen(scr, 900);  // cached before start

  r.request(true);
  r.service(0);
  feed(r, key_au(), 1000, true);
  feed(r, p_au(), 34334, false);
  r.service(0);
  CHECK(r.state() == RecState::Recording);
  CHECK(fs::exists(t.dir + "/record-0000.mp4"));
  CHECK(fs::exists(t.dir + "/record-0000.osd"));

  fake_now_ms = 1250;
  msg.payload = {MSP_DP_DRAW_STRING, 1, 2, 0, 'O', 'S', 'D', '2'};
  scr.apply(msg);
  msg.payload = {MSP_DP_DRAW_SCREEN};
  scr.apply(msg);
  r.on_osd_screen(scr, 1250);
  r.service(0);

  r.request(false);
  r.service(0);

  const auto osd = read_file(t.dir + "/record-0000.osd");
  REQUIRE(osd.size() == OsdFileWriter::kHeaderBytes + 2 * OsdFileWriter::kFrameBytes);
  CHECK((std::string(osd.begin(), osd.begin() + 4) == "BTFL"));
  const size_t f0 = OsdFileWriter::kHeaderBytes;
  const size_t f1 = f0 + OsdFileWriter::kFrameBytes;
  CHECK(osd[f0 + 4 + (1 * 53 + 5) * 2] == '1');
  CHECK(osd[f1 + 4 + (1 * 53 + 5) * 2] == '2');
  CHECK(osd_frame_ms(osd, 1) == 250u);
}

MTEST_MAIN
