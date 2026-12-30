// IGI floor watchdog. A Jaguar3 radio flies a low IGI floor for range; when
// its 40 MHz sends stall, the floor climbs in steps until they clear. Three
// inputs per tick: the longest video send, the chip TX queue backlog, and the
// channel's foreign busy airtime. Each one-second window is slow (a send of
// 30 ms or more, or a middle backlog reading of 60 % or more), clean (no slow
// send and a middle reading under 45 %), or murky (in between). The middle
// reading, not the deepest: the sender keeps the chip fed ahead of the air, so
// most of every frame waits in the chip queue and a healthy link peaks near
// 60 % at the top rung, yet empties before the next frame. A stall holds the
// queue full between frames. A window on a busy channel is
// not judged: foreign airtime stalls sends at any floor, and a raise cannot
// fix it. Two slow windows among the last three judged start a climb. While
// climbing, a slow or murky window raises again; three clean windows in a row
// keep the level. A climb that is not clean at the cap, or sees no judged
// window for 3 s, is undone, and the next episode waits out a hold that
// doubles each failure. Pure logic: the caller supplies the clock and the
// per-tick readings, and sets the radio's floor to result.level on Raised and
// Reverted.
#pragma once
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>

namespace mabur {

inline constexpr uint8_t kIgiFloorCap = 0x35;

struct IgiFloorParams {
  uint8_t base = 0, cap = 0;            // cap <= base: watchdog off
  uint32_t window_ms = 1000;
  uint64_t slow_us = 30000;
  // The window's middle chip TX queue reading (about ten a window); 0 = queue
  // signal off. A stall reads 60 % or more in at least three seconds of four.
  uint8_t queue_slow_pct = 60;
  // A real IGI stall reads a quiet channel (about 0 % busy); a jammer that
  // fills the TX queue reads about 50 %.
  uint8_t busy_max_pct = 20;            // 0 = busy gate off
  // Clean needs the middle reading under 45 %: a healthy link stays at 41 %
  // or less at the top rung, a stall reads 45 % or more in nine seconds of
  // ten. Between this and queue_slow_pct a window is murky: it does not
  // count slow toward starting a climb, but during one it raises, since a
  // level that only partly helps is not proven.
  uint8_t clean_backlog_pct = 45;
  // Three, not two: two clean windows in a row happen by chance under
  // interference.
  uint8_t keep_windows = 3;
  uint32_t settle_ms = 300;
  uint32_t history_ms = 30000;
  uint32_t abandon_ms = 3000;
  uint32_t hold_ms = 30000, hold_max_ms = 300000;
};

// A bench override value: decimal, or hex with 0x; a leading 0 is decimal,
// never octal. Anything else (empty, sign, junk, > 0x7f) is rejected.
inline bool parse_igi_floor(const char* s, uint8_t& out) {
  if (!s || !std::isdigit(static_cast<unsigned char>(s[0]))) return false;
  const int radix = (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) ? 16 : 10;
  char* end = nullptr;
  const unsigned long v = std::strtoul(s, &end, radix);
  if (*end || v > 0x7f) return false;
  out = static_cast<uint8_t>(v);
  return true;
}

// image_base = the build's starting floor. base_env / cap_env = the bench
// overrides' raw strings (nullptr when unset); an invalid one is ignored.
// A cap below the base becomes the base, which turns the watchdog off.
inline IgiFloorParams igi_floor_params(uint8_t image_base, const char* base_env,
                                       const char* cap_env) {
  IgiFloorParams p;
  p.base = image_base;
  p.cap = kIgiFloorCap;
  parse_igi_floor(base_env, p.base);
  parse_igi_floor(cap_env, p.cap);
  p.cap = std::max(p.cap, p.base);
  return p;
}

class IgiFloorWatchdog {
 public:
  enum class Event { None, Raised, Kept, Reverted };
  struct Result {
    Event event = Event::None;
    uint8_t from = 0, level = 0;        // level = the floor to have set now
    uint32_t longest_ms = 0;            // Raised: the raising window's longest send
    uint8_t backlog_pct = 0;            // Raised: the raising window's middle backlog reading
    uint32_t hold_s = 0;                // Reverted: seconds before a new episode
    int busy_pct = -1;                  // Raised: the raising window's highest busy reading
  };

  IgiFloorWatchdog(const IgiFloorParams& p, uint64_t now_ms)
      : p_(p), level_(p.base), hold_len_(p.hold_ms) { open(now_ms); }

  // One call per tick (about 100 ms). eligible: video is airing at 40 MHz, the
  // radio is up, no calibration is active, and no retune happened since the
  // previous call. longest_send_us: SendTimer::take_longest_us for that interval.
  // queue_backlog_pct: the chip TX queue in use right now (0 when unknown); a
  // low floor backs frames up in the chip while every USB send still returns fast.
  // busy_pct: the channel's foreign busy airtime in percent, -1 when unknown.
  Result step(uint64_t now_ms, bool eligible, uint64_t longest_send_us,
              uint8_t queue_backlog_pct, int busy_pct) {
    if (p_.cap <= p_.base) return none();
    // No judged window for abandon_ms (link gone, rung dropped to 20 MHz,
    // busy channel): the raise was never proven, so it does not stay.
    if (climbing_ && now_ms >= last_act_ + p_.abandon_ms) return fail(now_ms);
    if (now_ms <= win_start_) return none();  // settling after a level change
    const bool busy = p_.busy_max_pct != 0 && busy_pct >= p_.busy_max_pct;
    win_ok_ = win_ok_ && eligible && !busy;
    win_max_ = std::max(win_max_, longest_send_us);
    if (win_qn_ < kMaxReadings) win_qs_[win_qn_++] = queue_backlog_pct;
    win_busy_ = std::max(win_busy_, busy_pct);
    if (now_ms < win_start_ + p_.window_ms) return none();

    // A window stretched past twice its length (a starved thread, a clock
    // jump) is one ignored window, never several slow ones.
    const bool judged = win_ok_ && now_ms <= win_start_ + 2ull * p_.window_ms;
    const uint64_t longest = win_max_;
    uint8_t backlog = 0;  // the middle reading (the upper one of an even count)
    if (win_qn_ > 0) {
      std::nth_element(win_qs_, win_qs_ + win_qn_ / 2, win_qs_ + win_qn_);
      backlog = win_qs_[win_qn_ / 2];
    }
    const int win_busy = win_busy_;
    const bool slow = longest >= p_.slow_us ||
                      (p_.queue_slow_pct != 0 && backlog >= p_.queue_slow_pct);
    const bool clean = p_.queue_slow_pct == 0 || backlog < p_.clean_backlog_pct;
    open(now_ms);
    if (!judged) return none();

    if (climbing_) {
      // Slow or murky: this level is not proven, so climb on (or give up at
      // the cap). Only keep_windows clean windows in a row keep it.
      if (slow || !clean)
        return level_ < p_.cap ? raise(now_ms, longest, backlog, win_busy) : fail(now_ms);
      last_act_ = now_ms;
      if (++clean_n_ < p_.keep_windows) return none();
      hist_n_ = 0;
      hold_len_ = p_.hold_ms;
      climbing_ = false;
      Result r = none();
      r.event = Event::Kept;
      return r;
    }

    // Watching: the last three judged windows (newest first) of the past
    // history_ms, so two slow ones around a 20 MHz excursion still count.
    int n = std::min(hist_n_, 2);
    while (n > 0 && now_ms > hist_[n - 1].t + p_.history_ms) --n;
    hist_[2] = hist_[1]; hist_[1] = hist_[0];
    hist_[0] = {now_ms, slow};
    hist_n_ = n + 1;
    int slow_n = 0;
    for (int i = 0; i < hist_n_; ++i) slow_n += hist_[i].slow;
    if (slow_n < 2 || now_ms < hold_end_ || level_ >= p_.cap) return none();
    climbing_ = true;
    episode_base_ = level_;
    raises_ = 0;
    return raise(now_ms, longest, backlog, win_busy);
  }

  uint8_t level() const { return level_; }

 private:
  struct Judged { uint64_t t; bool slow; };

  Result none() const { Result r; r.from = r.level = level_; return r; }

  void open(uint64_t t) {
    win_start_ = t; win_ok_ = true; win_max_ = 0; win_qn_ = 0; win_busy_ = -1;
  }

  void changed(uint64_t now) { last_act_ = now; open(now + p_.settle_ms); }

  Result raise(uint64_t now, uint64_t longest_us, uint8_t backlog, int busy) {
    static constexpr uint8_t kSteps[] = {2, 4, 8};  // then straight to the cap
    Result r = none();
    const int up = raises_ < 3 ? kSteps[raises_] : p_.cap;
    level_ = static_cast<uint8_t>(std::min<int>(level_ + up, p_.cap));
    ++raises_;
    clean_n_ = 0;
    changed(now);
    r.event = Event::Raised;
    r.level = level_;
    r.longest_ms = static_cast<uint32_t>(longest_us / 1000);
    r.backlog_pct = backlog;
    r.busy_pct = busy;
    return r;
  }

  Result fail(uint64_t now) {
    Result r = none();
    level_ = episode_base_;
    climbing_ = false;
    hist_n_ = 0;
    hold_end_ = now + hold_len_;
    r.event = Event::Reverted;
    r.level = level_;
    r.hold_s = hold_len_ / 1000;
    hold_len_ = std::min(2 * hold_len_, p_.hold_max_ms);
    changed(now);
    return r;
  }

  IgiFloorParams p_;
  uint8_t level_;
  uint64_t win_start_ = 0, win_max_ = 0;
  // A judged window is at most two window lengths of 100 ms ticks; readings
  // past the room are left out.
  static constexpr int kMaxReadings = 32;
  uint8_t win_qs_[kMaxReadings] = {};
  int win_qn_ = 0;
  int win_busy_ = -1;
  bool win_ok_ = true;
  Judged hist_[3] = {};
  int hist_n_ = 0;
  bool climbing_ = false;
  int clean_n_ = 0;         // clean windows in a row at the current level
  uint8_t episode_base_ = 0;
  int raises_ = 0;
  uint64_t last_act_ = 0;   // the later of the last level change and judged window
  uint64_t hold_end_ = 0;   // no new episode before this
  uint32_t hold_len_;
};

}  // namespace mabur
