#ifndef MABUR_OSD_REC_H_
#define MABUR_OSD_REC_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "mabur/msp_dp.h"

namespace mabur {

// Replaces the extension after the last '.' following the last '/' or '\'
// (e.g. "record-0001.mp4", ".osd" -> "record-0001.osd"). Appends new_ext if
// the filename has no extension.
std::string replace_file_ext(const std::string& path, const char* new_ext);

// Writes Walksnail / OpenIPC msposd-compatible binary `.osd` files:
//   - 40-byte header: 4-byte FC identifier (e.g. "BTFL", "INAV", "ARDU")
//     followed by 36 zero bytes.
//   - Repeated 2124-byte frames: u32-LE time_millis + 20 * 53 u16-LE glyph
//     indices in row-major order (char | (page << 8)).
class OsdFileWriter {
 public:
  static constexpr size_t kHeaderBytes = 40;
  static constexpr size_t kFcTypeBytes = 4;
  static constexpr int kGridCols = 53;
  static constexpr int kGridRows = 20;
  static constexpr size_t kGridCells = kGridCols * kGridRows;
  static constexpr size_t kFrameBytes = 4 + kGridCells * 2;

  OsdFileWriter() = default;
  ~OsdFileWriter();
  OsdFileWriter(const OsdFileWriter&) = delete;
  OsdFileWriter& operator=(const OsdFileWriter&) = delete;

  bool open(const std::string& path, const char fc_id[4] = "BTFL");
  bool write_frame(uint32_t elapsed_ms, const MspScreen& screen);
  bool write_frame(uint32_t elapsed_ms, int rows, int cols, const uint16_t* cells);
  bool sync();
  void close(bool durable = false, std::optional<uint32_t> final_elapsed_ms = std::nullopt);

  bool is_open() const { return f_ != nullptr; }
  bool ok() const { return ok_; }
  uint64_t frames() const { return frames_; }
  const std::string& path() const { return path_; }

 private:
  bool write_raw_frame(uint32_t time_ms, const std::array<uint16_t, kGridCells>& grid);

  std::FILE* f_ = nullptr;
  std::string path_;
  bool ok_ = true;
  uint64_t frames_ = 0;
  uint32_t last_time_ms_ = 0;
  std::array<uint16_t, kGridCells> last_grid_{};
};

// Writes standard SubRip (`.srt`) sidecar files tracking timed text cues.
class SrtFileWriter {
 public:
  SrtFileWriter() = default;
  ~SrtFileWriter();
  SrtFileWriter(const SrtFileWriter&) = delete;
  SrtFileWriter& operator=(const SrtFileWriter&) = delete;

  bool open(const std::string& path);
  bool update(uint32_t elapsed_ms, const std::string& text);
  bool sync();
  void close(bool durable = false, std::optional<uint32_t> final_elapsed_ms = std::nullopt);

  bool is_open() const { return f_ != nullptr; }
  bool ok() const { return ok_; }
  uint32_t cues() const { return cues_; }
  const std::string& path() const { return path_; }

 private:
  bool write_cue(uint32_t start_ms, uint32_t end_ms, const std::string& text);

  std::FILE* f_ = nullptr;
  std::string path_;
  bool ok_ = true;
  uint32_t cues_ = 0;
  bool has_pending_ = false;
  uint32_t pending_start_ms_ = 0;
  std::string pending_text_;
};

// Ground-station link and picture telemetry formatted into the `.srt` cue line.
struct GsSrtFields {
  // Row 0 (Radio / Link)
  std::optional<int> channel;
  bool scan_auto = false;
  bool hopped = false;
  bool key_mismatch = false;
  bool version_mismatch = false;
  std::optional<int> mcs;
  std::optional<int> bw;
  std::optional<double> air_pct;
  std::vector<std::optional<double>> rssi_dbm;
  std::vector<std::optional<double>> snr_db;
  std::optional<int> soc_temp_c;
  std::optional<int> uplink_pct;
  bool uplink_dead = false;

  // Row 1 (Picture / Video)
  std::optional<double> mbps;
  int vid_w = 0;
  int vid_h = 0;
  std::optional<double> fps;
  bool rate_mismatch = false;
  double src_hz = 0.0;
  double panel_hz = 0.0;
  std::optional<double> jitter_ms;
  std::optional<int> lat_p50_ms;
  std::optional<int> lat_p99_ms;
  std::optional<double> pre_loss_pct;
  std::optional<double> post_loss_pct;
};

std::string format_gs_srt_line(const GsSrtFields& f);

// Coordinates companion `.osd` + `.srt` sidecars alongside a GS raw `.mp4`
// recording. Caches the latest OSD grid and SRT line while closed so every
// newly opened or rolled file starts with an immediate t=0 snapshot.
class RawSidecar {
 public:
  void set_fc_variant(const std::array<char, 4>& id);

  void open(const std::string& mp4_path, uint64_t t0_ms);
  void on_osd(int rows, int cols, const uint16_t* cells, uint64_t now_ms);
  void on_osd(const MspScreen& screen, uint64_t now_ms);
  void on_srt(const std::string& line, uint64_t now_ms);
  void sync();
  void close(uint64_t now_ms, bool durable = false);

  bool is_open() const { return open_; }
  const std::string& mp4_path() const { return mp4_path_; }

 private:
  uint32_t elapsed_ms(uint64_t now_ms) const;

  std::array<char, 4> fc_id_ = {'B', 'T', 'F', 'L'};
  bool open_ = false;
  std::string mp4_path_;
  uint64_t t0_ms_ = 0;

  bool have_osd_ = false;
  int cached_rows_ = 0;
  int cached_cols_ = 0;
  std::vector<uint16_t> cached_cells_;
  std::string cached_srt_;

  OsdFileWriter osd_;
  SrtFileWriter srt_;
};

}  // namespace mabur

#endif  // MABUR_OSD_REC_H_
