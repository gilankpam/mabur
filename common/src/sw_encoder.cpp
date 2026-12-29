#include "mabur/sw_encoder.h"

#include <cassert>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "mabur/gf256.h"
#include "mabur/sw_wire.h"
#include "mabur/fec_worker.h"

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

SwEncoder::SwEncoder(const SwConfig& cfg, uint32_t initial_seq, FecWorker* worker)
    : cfg_(cfg), worker_(worker), next_seq_(initial_seq) {
  if (cfg_.window < 2) cfg_.window = 2;
  if (cfg_.window > sw::kMaxWindow) cfg_.window = sw::kMaxWindow;
  stride_ = (static_cast<size_t>(cfg_.symbol_size) + 15) & ~static_cast<size_t>(15);
  fs_ = static_cast<size_t>(cfg_.symbol_size);
  // Only queued jobs read rows after later seals; a sync encoder builds each
  // repair at its seal from the newest window and needs no slack.
  cap_ = static_cast<size_t>(cfg_.window) + (worker_ ? kSlackRows : 0);
  ring_raw_.resize(stride_ * cap_ + 15);
  ring_ = ring_raw_.data();
  ring_ += (16 - (reinterpret_cast<uintptr_t>(ring_) & 15)) & 15;
  env_buf_.assign(sw::kSwHeaderLen + stride_, 0);
  if (worker_) {
    async_ = std::make_unique<AsyncState>();
    job_start_.assign(kTrackJobs, 0);
  }
}

SwEncoder::~SwEncoder() {
  if (async_) join();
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
  if (async_) drain_done(sink);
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
  h.repair = false;
  h.symbol_size = static_cast<uint16_t>(fs_);
  h.seq = next_seq_;
  if (frame_info_) {
    h.frame = true;
    h.window_len = frame_n_;
    h.repair_key = sw::frame_key(frame_no_, static_cast<uint8_t>(frame_seals_), frame_r_);
  }
  sw::pack_header(env_buf_.data(), h);
  sink(env_buf_.data(), sw::kSwHeaderLen + fs_);

  // A ring row stays readable for kSlackRows seals after leaving the
  // window; wait only while an unfinished queued job may still read the
  // row this seal is about to overwrite.
  // Acquire: pairs with run_job's release increment, so a job seen
  // finished here has finished reading the rows this seal overwrites.
  if (async_ && oldest_job_row_at_risk(std::memory_order_acquire)) wait_rows_free();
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
    emit_or_enqueue_repair(sink);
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
  return env;
}

void SwEncoder::emit_or_enqueue_repair(const SwEnvSink& sink, bool inline_build) {
  // Backlog bound (async only): the worker is more than kMaxBacklogJobs
  // repairs behind, so this credit is forfeited rather than queued. The
  // producer never waits and the ring never pins; the GS sees a lower
  // effective overhead for as long as the core stays slow. The credit
  // still consumes its repair_key so every repair that IS built stays
  // byte-identical to the sync encoder's (the key seeds the coefficients);
  // repairs_out counts built repairs only.
  if (async_ && !inline_build && worker_->depth() >= kMaxBacklogJobs) {
    ++gauge_backlog_drops_;
    ++repair_key_;
    tail_repair_pending_ = false;
    return;
  }
  const int wl = static_cast<int>(frame_active_ ? std::min(count_, frame_seals_) : count_);
  if (wl == 0) return;
  FecRepairJob j;
  j.eng = this;
  j.frame = frame_info_;
  j.sym = static_cast<uint16_t>(fs_);
  j.repair_key = frame_info_ ? sw::frame_key(frame_no_, frame_ridx_++, frame_r_) : repair_key_++;
  j.header_seq = next_seq_ - static_cast<uint32_t>(wl);
  j.window_len = wl;
  j.start_slot = (next_slot_ + cap_ - static_cast<size_t>(wl)) % cap_;
  ++repairs_out_;
  tail_repair_pending_ = false;
  if (!async_ || inline_build) {
    const auto env =
        build_repair(j.repair_key, j.header_seq, j.window_len, j.start_slot, j.frame, j.sym);
    sink(env.data(), env.size());
    return;
  }
  async_->outstanding.fetch_add(1, std::memory_order_relaxed);
  // The slot is written before the job becomes visible to the worker and
  // counted only once it is queued, so job number done_n always has its
  // start recorded.
  const bool tracked =
      enq_n_ - async_->done_n.load(std::memory_order_relaxed) < kTrackJobs;
  if (tracked) job_start_[enq_n_ % kTrackJobs] = j.header_seq;
  if (!tracked || !worker_->try_enqueue(j)) {  // full: inline
    ++gauge_inline_full_;
    run_job(j, /*queued=*/false);
    return;
  }
  ++enq_n_;
  const uint64_t d = worker_->depth();
  if (d > gauge_enq_depth_max_) gauge_enq_depth_max_ = d;
}

void SwEncoder::execute_repair_job(const FecRepairJob& j) {
  run_job(j, /*queued=*/true);
}

bool SwEncoder::oldest_job_row_at_risk(std::memory_order mo) const {
  // A stale (lower) done_n only names an older job, which errs towards a
  // join. Seq arithmetic is modulo 2^32, like the wire seq.
  const uint32_t done = async_->done_n.load(mo);
  if (done == enq_n_) return false;
  const uint32_t age = next_seq_ - job_start_[done % kTrackJobs];
  return age >= static_cast<uint32_t>(job_row_reach());
}

void SwEncoder::wait_rows_free() {
  const uint64_t t0 = gauge_now_us();
  while (oldest_job_row_at_risk()) { /* spin */ }
  const uint64_t us = gauge_now_us() - t0;
  ++gauge_join_waits_;
  gauge_join_wait_us_ += us;
  if (us > gauge_join_wait_max_us_) gauge_join_wait_max_us_ = us;
  // One acquire load pairs with run_job's release increment: every job
  // counted in done_n has finished reading its rows before the row is
  // written. The loop itself reads relaxed (join() has the reason).
  (void)async_->done_n.load(std::memory_order_acquire);
}

void SwEncoder::run_job(const FecRepairJob& j, bool queued) {
  // Precondition: async mode. Only FecWorker::loop (through
  // execute_repair_job) and the inline queue-full fallback get here; both
  // exist only when async_ is set.
  assert(async_);
  const uint64_t t0 = gauge_now_us();
  auto env = build_repair(j.repair_key, j.header_seq, j.window_len, j.start_slot, j.frame, j.sym);
  async_->gauge_jobs.fetch_add(1, std::memory_order_relaxed);
  async_->gauge_build_us.fetch_add(gauge_now_us() - t0,
                                   std::memory_order_relaxed);
  {
    std::lock_guard<std::mutex> l(async_->done_m);
    async_->done.push_back(std::move(env));
  }
  if (queued) async_->done_n.fetch_add(1, std::memory_order_release);
  async_->outstanding.fetch_sub(1, std::memory_order_release);
}

void SwEncoder::drain_done(const SwEnvSink& sink) {
  // Swap the done list out under the lock, deliver outside it: the worker
  // never waits on the sink (which may run the SBI pack + CRC).
  std::vector<std::vector<uint8_t>> done;
  {
    std::lock_guard<std::mutex> l(async_->done_m);
    if (async_->done.empty()) return;
    done.swap(async_->done);
  }
  for (auto& e : done) sink(e.data(), e.size());
}

void SwEncoder::join() {
  if (async_->outstanding.load(std::memory_order_relaxed) != 0) {
    const uint64_t t0 = gauge_now_us();
    while (async_->outstanding.load(std::memory_order_relaxed) != 0) { /* spin */ }
    const uint64_t us = gauge_now_us() - t0;
    ++gauge_join_waits_;
    gauge_join_wait_us_ += us;
    if (us > gauge_join_wait_max_us_) gauge_join_wait_max_us_ = us;
  }
  // One acquire LOAD (not a fence) pairs with execute_repair_job's
  // fetch_sub(release), publishing the worker's writes (done list, env
  // bytes). A fence would be equivalent per the standard, but TSAN cannot
  // model fence-based synchronization — a load keeps this verifiable.
  (void)async_->outstanding.load(std::memory_order_acquire);
}

SwEncoder::SwFecGauge SwEncoder::take_fec_gauge() {
  SwFecGauge g;
  if (async_) {
    g.jobs = async_->gauge_jobs.load(std::memory_order_relaxed);
    g.build_us = async_->gauge_build_us.load(std::memory_order_relaxed);
  }
  g.inline_full = gauge_inline_full_;
  g.join_waits = gauge_join_waits_;
  g.join_wait_us = gauge_join_wait_us_;
  g.join_wait_max_us = gauge_join_wait_max_us_;
  g.enq_depth_max = gauge_enq_depth_max_;
  g.backlog_drops = gauge_backlog_drops_;
  g.frame_end_repairs = gauge_frame_end_repairs_;
  g.frame_end_us = gauge_frame_end_us_;
  gauge_join_wait_max_us_ = 0;
  gauge_enq_depth_max_ = 0;
  return g;
}

std::vector<std::vector<uint8_t>> SwEncoder::finish() {
  std::vector<std::vector<uint8_t>> out;
  if (async_) {
    join();
    drain_done([&](const uint8_t* e, size_t n) { out.emplace_back(e, e + n); });
  }
  return out;
}

std::vector<std::vector<uint8_t>> SwEncoder::collect() {
  std::vector<std::vector<uint8_t>> out;
  collect([&](const uint8_t* e, size_t n) { out.emplace_back(e, e + n); });
  return out;
}

void SwEncoder::collect(const SwEnvSink& sink) {
  if (async_) drain_done(sink);
}

bool SwEncoder::repairs_outstanding() const {
  // Acquire (one load per harvest, not a spin): a zero pairs with
  // execute_repair_job's release decrement, so the caller's next
  // drain_done sees every parked envelope.
  return async_ && async_->outstanding.load(std::memory_order_acquire) != 0;
}

std::vector<std::vector<uint8_t>> SwEncoder::flush() {
  std::vector<std::vector<uint8_t>> out;
  flush([&](const uint8_t* e, size_t n) { out.emplace_back(e, e + n); });
  return out;
}

void SwEncoder::flush(const SwEnvSink& sink) {
  seal_current(sink);
  if (frame_active_) {
    // Close the frame: spend whatever credit its tail held, rounded up and
    // built inline so the repairs leave with the frame instead of waiting
    // on a later harvest. The remainder is forgiven, not carried — each
    // frame gets its own share.
    const uint64_t t0 = gauge_now_us();
    // A frame that announced its repair count sends exactly that many.
    const size_t k = frame_info_ ? frame_r_
                     : credit_ > 1e-9 ? static_cast<size_t>(std::ceil(credit_ - 1e-9)) : 0;
    for (size_t i = 0; i < k; ++i) emit_or_enqueue_repair(sink, /*inline_build=*/true);
    gauge_frame_end_repairs_ += k;
    gauge_frame_end_us_ += gauge_now_us() - t0;
    credit_ = 0.0;
    tail_repair_pending_ = false;
    frame_active_ = false;
    frame_info_ = false;
    fs_ = static_cast<size_t>(cfg_.symbol_size);
  } else if (tail_repair_pending_ && count_ > 0) {
    emit_or_enqueue_repair(sink);
  }
  // No join here (fec-join-delete): the frame-end spin-wait for
  // the worker was 64 % of the hot thread's samples at 18 Mb/s. Repairs
  // still building surface at the next add_packet/flush/collect drain;
  // SwDecoder has no ordering contract and its horizon (~80 ms) dwarfs the
  // ≤5 ms harvest cadence. finish() keeps the joining form for shutdown.
  if (async_) drain_done(sink);
}

}  // namespace mabur
