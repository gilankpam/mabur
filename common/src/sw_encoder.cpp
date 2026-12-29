#include "mabur/sw_encoder.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "mabur/gf256.h"
#include "mabur/sw_wire.h"

namespace mabur {
namespace {
uint64_t gauge_now_us() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}
}  // namespace

size_t frame_hold_syms(size_t n_syms, int window, double overhead, int blocks_per_body) {
  if (overhead <= 0.0) return 0;
  const size_t w = static_cast<size_t>(window);
  if (n_syms <= w) return n_syms;
  const double want = static_cast<double>(blocks_per_body) / overhead;
  size_t hold = want > 1e-9 ? static_cast<size_t>(std::ceil(want - 1e-9)) : 0;
  hold = std::min(hold, w);
  hold = std::min(hold, n_syms);
  return hold;
}

SwEncoder::SwEncoder(const SwConfig& cfg, uint32_t initial_seq)
    : cfg_(cfg), next_seq_(initial_seq) {
  if (cfg_.window < 2) cfg_.window = 2;
  if (cfg_.window > sw::kMaxWindow) cfg_.window = sw::kMaxWindow;
  stride_ = (static_cast<size_t>(cfg_.symbol_size) + 15) & ~static_cast<size_t>(15);
  fs_ = static_cast<size_t>(cfg_.symbol_size);
  cap_ = static_cast<size_t>(cfg_.window);
  ring_raw_.resize(stride_ * cap_ + 15);
  ring_ = ring_raw_.data();
  ring_ += (16 - (reinterpret_cast<uintptr_t>(ring_) & 15)) & 15;
  env_buf_.assign(sw::kSwHeaderLen + stride_, 0);
}

void SwEncoder::append_to_current(const uint8_t* a, size_t alen, const uint8_t* b, size_t blen) {
  uint8_t* p = env_buf_.data() + sw::kSwHeaderLen + cur_len_;
  const uint16_t ln = static_cast<uint16_t>(alen + blen);
  p[0] = static_cast<uint8_t>(ln & 0xFF);
  p[1] = static_cast<uint8_t>((ln >> 8) & 0xFF);
  if (alen) std::memcpy(p + 2, a, alen);
  if (blen) std::memcpy(p + 2 + alen, b, blen);
  cur_len_ += 2 + alen + blen;
}

std::vector<std::vector<uint8_t>> SwEncoder::add_packet(const uint8_t* data, size_t len) {
  std::vector<std::vector<uint8_t>> out;
  add_packet(data, len, [&](const uint8_t* e, size_t n) { out.emplace_back(e, e + n); });
  return out;
}

void SwEncoder::add_packet(const uint8_t* data, size_t len, const SwEnvSink& sink) {
  add_packet(data, len, nullptr, 0, sink);
}

void SwEncoder::add_packet(const uint8_t* a, size_t alen, const uint8_t* b, size_t blen,
                           const SwEnvSink& sink) {
  const size_t len = alen + blen;
  if (len + 2 > fs_) {
    ++oversize_drops_;
    return;
  }
  const size_t needed = 2 + len;
  const size_t remaining = fs_ - cur_len_;
  if (needed > remaining) seal_current(sink);
  append_to_current(a, alen, b, blen);
}

void SwEncoder::begin_frame(size_t n_syms, size_t hold_syms, int frame_no, size_t sym_size) {
  frame_active_ = true;
  frame_front_ = n_syms - std::min(hold_syms, n_syms);
  frame_seals_ = 0;
  frame_info_ = frame_no >= 0 && frame_front_ == 0 && n_syms >= 1 &&
                n_syms <= static_cast<size_t>(cfg_.window);
  if (frame_info_) {
    const double total = credit_ + static_cast<double>(n_syms) * cfg_.overhead;
    const size_t r = total > 1e-9 ? static_cast<size_t>(std::ceil(total - 1e-9)) : 0;
    frame_no_ = static_cast<uint16_t>(frame_no);
    frame_n_ = static_cast<uint8_t>(n_syms);
    frame_r_ = static_cast<uint8_t>(std::min<size_t>(r, 255));
    frame_ridx_ = 0;
  }
  // The caller flushed the frame before, so no symbol is half built.
  const size_t ss = static_cast<size_t>(cfg_.symbol_size);
  fs_ = frame_info_ && cur_len_ == 0 && sym_size >= 3 && sym_size < ss ? sym_size : ss;
}

void SwEncoder::seal_current(const SwEnvSink& sink) {
  if (cur_len_ == 0) return;
  const size_t ss = static_cast<size_t>(cfg_.symbol_size);
  uint8_t* sym = env_buf_.data() + sw::kSwHeaderLen;
  if (cur_len_ < ss) std::memset(sym + cur_len_, 0, ss - cur_len_);

  sw::SwHeader h;
  h.sid = cfg_.sid;
  h.repair = false;
  h.symbol_size = static_cast<uint16_t>(fs_);
  h.seq = next_seq_;
  if (frame_info_) {
    h.frame = true;
    h.window_len = frame_n_;
    h.repair_key = sw::frame_key(frame_no_, static_cast<uint8_t>(frame_seals_), frame_r_);
  }
  sw::pack_header(env_buf_.data(), h);
  sw::seal(env_buf_.data(), sw::kSwHeaderLen + fs_);
  sink(env_buf_.data(), sw::kSwHeaderLen + fs_);

  std::memcpy(ring_ + next_slot_ * stride_, sym, ss);
  next_slot_ = (next_slot_ + 1) % cap_;
  if (count_ < static_cast<size_t>(cfg_.window)) ++count_;
  cur_len_ = 0;
  ++next_seq_;
  ++sources_out_;
  tail_repair_pending_ = true;

  credit_ += cfg_.overhead;
  if (frame_active_) {
    // Hold this seal's credit if it falls in the frame's tail (frame_hold_syms
    // sized frame_front_ so the tail's accrued credit rounds up to about one
    // body's worth of repair blocks, built inline when flush() closes the
    // frame). Credit before the tail spends as usual, same as an undeclared
    // stream, so a frame bigger than the window stays protected throughout.
    if (++frame_seals_ > frame_front_) return;
  }
  while (credit_ >= 1.0) {
    emit_repair(sink);
    credit_ -= 1.0;
  }
}

std::vector<uint8_t> SwEncoder::build_repair(uint32_t repair_key,
                                             uint32_t header_seq,
                                             int window_len,
                                             size_t start_slot, bool frame, size_t sym) const {
  // A frame cut to shorter symbols: its rows are zero past that length, so
  // the repair is built and sent that short too.
  const size_t ss = sym ? sym : static_cast<size_t>(cfg_.symbol_size);
  const size_t span = (ss + 15) & ~static_cast<size_t>(15);
  sw::SwHeader h;
  h.sid = cfg_.sid;
  h.repair = true;
  h.frame = frame;
  h.symbol_size = static_cast<uint16_t>(ss);
  h.seq = header_seq;
  h.window_len = static_cast<uint8_t>(window_len);
  h.repair_key = repair_key;

  // The envelope is built stride_ (= ss rounded up to 16) bytes long so
  // the GF kernel never runs its scalar tail, then trimmed back to ss:
  // ring rows are stride_ wide, and out bytes past ss are discarded, so
  // whatever the row padding holds cannot reach the wire.
  std::vector<uint8_t> env;
  env.reserve(sw::kSwHeaderLen + stride_);
  sw::pack_header(env, h);
  const size_t off = env.size();
  env.insert(env.end(), span, 0);

  uint8_t coeffs[sw::kMaxWindow];
  const uint8_t* rows[sw::kMaxWindow];
  sw::repair_coeffs(repair_key, window_len, coeffs);
  for (int i = 0; i < window_len; ++i)
    rows[i] = ring_ + ((start_slot + static_cast<size_t>(i)) % cap_) * stride_;
  gf::lincomb_rows(env.data() + off, rows, coeffs, window_len, span);
  env.resize(off + ss);
  sw::seal(env.data(), env.size());
  return env;
}

void SwEncoder::emit_repair(const SwEnvSink& sink) {
  const int wl = static_cast<int>(frame_active_ ? std::min(count_, frame_seals_) : count_);
  if (wl == 0) return;
  const uint32_t key =
      frame_info_ ? sw::frame_key(frame_no_, frame_ridx_++, frame_r_) : repair_key_++;
  ++repairs_out_;
  tail_repair_pending_ = false;
  const auto env = build_repair(key, next_seq_ - static_cast<uint32_t>(wl), wl,
                                (next_slot_ + cap_ - static_cast<size_t>(wl)) % cap_, frame_info_,
                                fs_);
  sink(env.data(), env.size());
}

void SwEncoder::emit_frame_repairs(size_t k, const SwEnvSink& sink) {
  const size_t wl = std::min(count_, frame_seals_);
  if (wl == 0 || k == 0) return;
  const size_t start = (next_slot_ + cap_ - wl) % cap_;
  const size_t span = (fs_ + 15) & ~static_cast<size_t>(15);
  const uint8_t* rows[sw::kMaxWindow];
  for (size_t i = 0; i < wl; ++i) rows[i] = ring_ + ((start + i) % cap_) * stride_;

  sw::SwHeader h;
  h.sid = cfg_.sid;
  h.repair = true;
  h.frame = true;
  h.symbol_size = static_cast<uint16_t>(fs_);
  h.seq = next_seq_ - static_cast<uint32_t>(wl);
  h.window_len = static_cast<uint8_t>(wl);
  std::vector<std::vector<uint8_t>> envs(k);
  std::vector<uint8_t> coeffs(k * wl);
  for (size_t j = 0; j < k; ++j) {
    h.repair_key = sw::frame_key(frame_no_, frame_ridx_++, frame_r_);
    envs[j].reserve(sw::kSwHeaderLen + span);
    sw::pack_header(envs[j], h);
    envs[j].resize(sw::kSwHeaderLen + span);
    sw::repair_coeffs(h.repair_key, static_cast<int>(wl), coeffs.data() + j * wl);
  }
  // One repair at a time pulls every source row through L1 once per repair.
  // When the rows do not fit there, every repair is built for one 64-byte
  // band of the symbols before the next band is read: 1.1x on a 33-symbol
  // frame, 1.3x on a full 128-symbol one (Cortex-A7). The bytes are the same.
  const size_t band = wl * span > 16384 ? 64 : span;
  const uint8_t* brows[sw::kMaxWindow];
  for (size_t off = 0; off < span; off += band) {
    const size_t bl = std::min(band, span - off);
    for (size_t i = 0; i < wl; ++i) brows[i] = rows[i] + off;
    for (size_t j = 0; j < k; ++j)
      gf::lincomb_rows(envs[j].data() + sw::kSwHeaderLen + off, brows,
                       coeffs.data() + j * wl, static_cast<int>(wl), bl);
  }
  for (size_t j = 0; j < k; ++j) {
    envs[j].resize(sw::kSwHeaderLen + fs_);
    sw::seal(envs[j].data(), envs[j].size());
    sink(envs[j].data(), envs[j].size());
  }
  repairs_out_ += k;
  tail_repair_pending_ = false;
}

std::vector<std::vector<uint8_t>> SwEncoder::flush() {
  std::vector<std::vector<uint8_t>> out;
  flush([&](const uint8_t* e, size_t n) { out.emplace_back(e, e + n); });
  return out;
}

void SwEncoder::flush(const SwEnvSink& sink) {
  seal_current(sink);
  if (frame_active_) {
    // Close the frame: spend whatever credit its tail held, rounded up, so
    // the repairs leave with the frame. The remainder is forgiven, not
    // carried — each frame gets its own share.
    const uint64_t t0 = gauge_now_us();
    // A frame that announced its repair count sends exactly that many.
    const size_t k = frame_info_ ? frame_r_
                     : credit_ > 1e-9 ? static_cast<size_t>(std::ceil(credit_ - 1e-9)) : 0;
    if (frame_info_) emit_frame_repairs(k, sink);
    else for (size_t i = 0; i < k; ++i) emit_repair(sink);
    gauge_frame_end_repairs_ += k;
    gauge_frame_end_us_ += gauge_now_us() - t0;
    credit_ = 0.0;
    tail_repair_pending_ = false;
    frame_active_ = false;
    frame_info_ = false;
    fs_ = static_cast<size_t>(cfg_.symbol_size);
  } else if (tail_repair_pending_ && count_ > 0) {
    emit_repair(sink);
  }
}

}  // namespace mabur
