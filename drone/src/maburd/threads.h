#pragma once
// Thread naming/placement helpers and the steady clock shared by maburd.
#include <chrono>
#include <cstdint>
#include <string>

namespace mabur::maburd {

void name_thread(const char* n);

// Core-placement policy (findings §19). The SSC338Q has two A7s and the
// frame producer is the pacer for the whole link: it gets a core to itself,
// because every txq.push notify lets the TX writer preempt it mid-frame
// when they share one.
//
// Applied as: process affinity -> core 0 BEFORE any thread exists (radio,
// venc SDK and USB threads all inherit it), then the hot thread moves
// itself to core 1.
//
// On core 0 the TX writer runs at the top nice level. At the default level it
// takes turns with the receive loop and the OSD, hands over ~6,100 packets/s
// where nice -20 reaches ~7,400 (MCS5/40), and the queue backs up until the
// agent sheds frames.
//
// At that level the writer must never spin on something another core-0
// thread holds: it gets ~99 % of the core, so the holder needs ~600 ms to let
// go (SCHED_FIFO: never, the drone hangs). Hence the mutex in RadioTx, the
// sleep in await_retune_gate and the libusb patch in tools/build-arm.sh.
//
// Guarded on exactly-2 online CPUs: that is the deployment target, and it
// keeps a dev host (where this same binary builds and runs) from cramming
// every thread onto CPU 0.
constexpr int kHotCore = 1;
constexpr int kRestCore = 0;
constexpr int kTxWriterNice = -20;

bool two_core_target();
void pin_self_to(int cpu);
void set_self_nice(int nice);
int repin_inherited_threads(const char* comm, int cpu);

void touch_update_file(const std::string& dir, const char* name);

inline uint64_t now_steady_ms() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

// µs sibling for the dq_split gauge: the intervals it separates (venc-ring
// wait 0–5 ms, FEC/SBI CPU, queue wait) are each of the same order as
// now_steady_ms()'s 1 ms quantum, so a ms clock cannot split them.
inline uint64_t now_steady_us() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

}  // namespace mabur::maburd
