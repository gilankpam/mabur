#include "mabur/osd_rec.h"

#include <algorithm>
#include <cstring>
#include <unistd.h>

#include "mabur/raw_dvr.h"

namespace mabur {
namespace {

bool is_printable_fc_id(const char id[4]) {
  if (!id) return false;
  for (int i = 0; i < 4; ++i) {
    const unsigned char c = static_cast<unsigned char>(id[i]);
    if (c < 0x20 || c > 0x7E) return false;
  }
  return true;
}

uint16_t normalize_cell(uint16_t cell) {
  const uint8_t ch = static_cast<uint8_t>(cell & 0xFF);
  return (ch == 0 || ch == 0x20) ? 0 : cell;
}

void put_u16_le(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

void put_u32_le(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

bool sync_file(std::FILE* f) {
  if (!f) return false;
  if (std::fflush(f) != 0) return false;
  return ::fsync(fileno(f)) == 0;
}

std::string format_srt_time(uint32_t ms) {
  const uint32_t hours = ms / 3600000;
  const uint32_t minutes = (ms % 3600000) / 60000;
  const uint32_t seconds = (ms % 60000) / 1000;
  const uint32_t millis = ms % 1000;
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%02u:%02u:%02u,%03u",
                hours, minutes, seconds, millis);
  return buf;
}

}  // namespace

std::string replace_file_ext(const std::string& path, const char* new_ext) {
  const std::string ext = new_ext ? new_ext : "";
  const size_t sep = path.find_last_of("/\\");
  const size_t dot = path.find_last_of('.');
  if (dot != std::string::npos && (sep == std::string::npos || dot > sep)) {
    return path.substr(0, dot) + ext;
  }
  return path + ext;
}

OsdFileWriter::~OsdFileWriter() { close(false); }

bool OsdFileWriter::open(const std::string& path, const char fc_id[4]) {
  close(false);
  path_ = path;
  ok_ = true;
  frames_ = 0;
  last_time_ms_ = 0;
  last_grid_.fill(0);

  f_ = std::fopen(path.c_str(), "wb");
  if (!f_) {
    ok_ = false;
    return false;
  }

  uint8_t hdr[kHeaderBytes] = {};
  const char* id = is_printable_fc_id(fc_id) ? fc_id : "BTFL";
  std::memcpy(hdr, id, kFcTypeBytes);
  if (std::fwrite(hdr, 1, kHeaderBytes, f_) != kHeaderBytes || std::fflush(f_) != 0) {
    ok_ = false;
    std::fclose(f_);
    f_ = nullptr;
    return false;
  }
  return true;
}

bool OsdFileWriter::write_frame(uint32_t elapsed_ms, const MspScreen& screen) {
  if (!f_ || !ok_) return false;
  std::array<uint16_t, kGridCells> grid{};
  // shortcut: Walksnail / msposd `.osd` is a fixed 53x20 grid, so a 60x22
  // DisplayPort canvas (option 3) clips columns >= 53 and rows >= 20.
  const int rows = std::min(screen.rows(), kGridRows);
  const int cols = std::min(screen.cols(), kGridCols);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      grid[static_cast<size_t>(r) * kGridCols + static_cast<size_t>(c)] =
          normalize_cell(screen.cell(r, c));
    }
  }
  const uint32_t t = std::max(elapsed_ms, last_time_ms_);
  return write_raw_frame(t, grid);
}

bool OsdFileWriter::write_frame(uint32_t elapsed_ms, int rows, int cols,
                                const uint16_t* cells) {
  if (!f_ || !ok_) return false;
  std::array<uint16_t, kGridCells> grid{};
  if (cells && rows > 0 && cols > 0) {
    const int copy_r = std::min(rows, kGridRows);
    const int copy_c = std::min(cols, kGridCols);
    for (int r = 0; r < copy_r; ++r) {
      for (int c = 0; c < copy_c; ++c) {
        grid[static_cast<size_t>(r) * kGridCols + static_cast<size_t>(c)] =
            normalize_cell(cells[static_cast<size_t>(r) * static_cast<size_t>(cols) +
                                 static_cast<size_t>(c)]);
      }
    }
  }
  const uint32_t t = std::max(elapsed_ms, last_time_ms_);
  return write_raw_frame(t, grid);
}

bool OsdFileWriter::write_raw_frame(uint32_t time_ms,
                                    const std::array<uint16_t, kGridCells>& grid) {
  if (!f_ || !ok_) return false;
  uint8_t buf[kFrameBytes];
  put_u32_le(buf, time_ms);
  for (size_t i = 0; i < kGridCells; ++i) {
    put_u16_le(buf + 4 + i * 2, grid[i]);
  }
  if (std::fwrite(buf, 1, kFrameBytes, f_) != kFrameBytes || std::fflush(f_) != 0) {
    ok_ = false;
    return false;
  }
  last_time_ms_ = time_ms;
  last_grid_ = grid;
  ++frames_;
  return true;
}

bool OsdFileWriter::sync() {
  if (!f_ || !ok_) return false;
  if (!sync_file(f_)) {
    ok_ = false;
    return false;
  }
  return true;
}

void OsdFileWriter::close(bool durable, std::optional<uint32_t> final_elapsed_ms) {
  if (!f_) return;
  if (ok_) {
    // External players such as walksnail-osd-tool divide by (frame_count - 1)
    // to estimate the frame interval, so ensure at least two frames when any
    // frame was written and extend the final timestamp to cover the clip end.
    if (frames_ == 1) {
      const uint32_t end_ms =
          std::max(final_elapsed_ms.value_or(last_time_ms_ + 1), last_time_ms_ + 1);
      (void)write_raw_frame(end_ms, last_grid_);
    } else if (frames_ > 1 && final_elapsed_ms && *final_elapsed_ms > last_time_ms_) {
      (void)write_raw_frame(*final_elapsed_ms, last_grid_);
    }
    if (ok_ && durable) (void)sync();
  }
  std::fclose(f_);
  f_ = nullptr;
}

SrtFileWriter::~SrtFileWriter() { close(false); }

bool SrtFileWriter::open(const std::string& path) {
  close(false);
  path_ = path;
  ok_ = true;
  cues_ = 0;
  has_pending_ = false;
  pending_start_ms_ = 0;
  pending_text_.clear();

  f_ = std::fopen(path.c_str(), "w");
  if (!f_) {
    ok_ = false;
    return false;
  }
  return true;
}

bool SrtFileWriter::update(uint32_t elapsed_ms, const std::string& text) {
  if (!f_ || !ok_) return false;
  if (text.empty()) return true;
  if (!has_pending_) {
    has_pending_ = true;
    pending_start_ms_ = elapsed_ms;
    pending_text_ = text;
    return true;
  }
  const uint32_t t = std::max(elapsed_ms, pending_start_ms_);
  if (t > pending_start_ms_ && (text != pending_text_ || t - pending_start_ms_ >= 1000)) {
    if (!write_cue(pending_start_ms_, t, pending_text_)) return false;
    pending_start_ms_ = t;
    pending_text_ = text;
  }
  return true;
}

bool SrtFileWriter::write_cue(uint32_t start_ms, uint32_t end_ms, const std::string& text) {
  if (!f_ || !ok_) return false;
  const uint32_t seq = cues_ + 1;
  const std::string s = format_srt_time(start_ms);
  const std::string e = format_srt_time(end_ms);
  if (std::fprintf(f_, "%u\n%s --> %s\n%s\n\n", seq, s.c_str(), e.c_str(),
                   text.c_str()) < 0 ||
      std::fflush(f_) != 0) {
    ok_ = false;
    return false;
  }
  cues_ = seq;
  return true;
}

bool SrtFileWriter::sync() {
  if (!f_ || !ok_) return false;
  if (!sync_file(f_)) {
    ok_ = false;
    return false;
  }
  return true;
}

void SrtFileWriter::close(bool durable, std::optional<uint32_t> final_elapsed_ms) {
  if (!f_) return;
  if (ok_ && has_pending_) {
    const uint32_t end_ms =
        std::max(final_elapsed_ms.value_or(pending_start_ms_ + 1000), pending_start_ms_ + 1);
    (void)write_cue(pending_start_ms_, end_ms, pending_text_);
    has_pending_ = false;
  }
  if (ok_ && durable) (void)sync();
  std::fclose(f_);
  f_ = nullptr;
}

void RawSidecar::set_fc_variant(const std::array<char, 4>& id) { fc_id_ = id; }

uint32_t RawSidecar::elapsed_ms(uint64_t now_ms) const {
  if (now_ms <= t0_ms_) return 0;
  const uint64_t diff = now_ms - t0_ms_;
  return static_cast<uint32_t>(std::min<uint64_t>(diff, 0xFFFFFFFFull));
}

void RawSidecar::open(const std::string& mp4_path, uint64_t t0_ms) {
  close(t0_ms, false);
  if (mp4_path.empty()) return;
  mp4_path_ = mp4_path;
  t0_ms_ = t0_ms;
  open_ = true;

  if (osd_.open(replace_file_ext(mp4_path, ".osd"), fc_id_.data())) {
    if (have_osd_) {
      (void)osd_.write_frame(0, cached_rows_, cached_cols_, cached_cells_.data());
    } else {
      (void)osd_.write_frame(0, 0, 0, nullptr);
    }
  }
  if (srt_.open(replace_file_ext(mp4_path, ".srt"))) {
    if (!cached_srt_.empty()) {
      (void)srt_.update(0, cached_srt_);
    }
  }
}

void RawSidecar::on_osd(int rows, int cols, const uint16_t* cells, uint64_t now_ms) {
  if (rows > 0 && cols > 0 && cells) {
    have_osd_ = true;
    cached_rows_ = rows;
    cached_cols_ = cols;
    cached_cells_.assign(cells, cells + static_cast<size_t>(rows) * static_cast<size_t>(cols));
  }
  if (open_ && osd_.is_open()) {
    (void)osd_.write_frame(elapsed_ms(now_ms), rows, cols, cells);
  }
}

void RawSidecar::on_osd(const MspScreen& screen, uint64_t now_ms) {
  const int rows = screen.rows();
  const int cols = screen.cols();
  have_osd_ = true;
  cached_rows_ = rows;
  cached_cols_ = cols;
  cached_cells_.resize(static_cast<size_t>(rows) * static_cast<size_t>(cols));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      cached_cells_[static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c)] =
          screen.cell(r, c);
    }
  }
  if (open_ && osd_.is_open()) {
    (void)osd_.write_frame(elapsed_ms(now_ms), screen);
  }
}

void RawSidecar::on_srt(const std::string& line, uint64_t now_ms) {
  if (!line.empty()) cached_srt_ = line;
  if (open_ && srt_.is_open() && !line.empty()) {
    (void)srt_.update(elapsed_ms(now_ms), line);
  }
}

void RawSidecar::follow(const RawDvr& dvr, uint64_t now_ms) {
  if (dvr.state() == RawDvr::State::Recording) {
    if (!open_ || dvr.path() != mp4_path_) {
      if (open_) close(now_ms, /*durable=*/false);
      open(dvr.path(), now_ms);
    }
  } else if (open_) {
    close(now_ms, /*durable=*/false);
  }
}

void RawSidecar::close(uint64_t now_ms, bool durable) {
  if (!open_) return;
  const uint32_t end_ms = elapsed_ms(now_ms);
  if (osd_.is_open()) osd_.close(durable, end_ms);
  if (srt_.is_open()) srt_.close(durable, end_ms);
  open_ = false;
  mp4_path_.clear();
}

}  // namespace mabur
