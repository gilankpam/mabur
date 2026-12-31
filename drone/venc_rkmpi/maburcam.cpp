// maburcam: runs only maburd's camera and encoder, no radio, and reports what
// comes out. The first check on a new Rockchip board (docs/luckfox-rv1103.md).
//
//   maburcam <mabur.toml> [seconds] [kbps] [out.h265]
//
// Exits 0 when the frame rate, the droppable-frame split and the ring are good.
#include <sys/resource.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <vector>

#include "config.h"
#include "timing.h"
#include "venc_core.h"
extern "C" {
#include "venc_frame_ring.h"
}

namespace {
std::atomic<bool> g_fault{false};

void on_fault(void*, const char* what) {
  std::fprintf(stderr, "ERROR: %s\n", what);
  g_fault = true;
}

long meminfo_kb(const char* key) {
  long kb = -1;
  if (FILE* f = std::fopen("/proc/meminfo", "r")) {
    char line[128];
    while (std::fgets(line, sizeof line, f))
      if (std::strncmp(line, key, std::strlen(key)) == 0)
        std::sscanf(line + std::strlen(key), ": %ld", &kb);
    std::fclose(f);
  }
  return kb;
}

double cpu_s() {
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
  return static_cast<double>(u.ru_utime.tv_sec + u.ru_stime.tv_sec) +
         static_cast<double>(u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6;
}

struct Tally {
  unsigned idr = 0, base = 0, droppable = 0;
  uint64_t bytes = 0, enc_sum = 0;
  unsigned enc_max = 0, gap_max = 0;
  unsigned frames() const { return idr + base + droppable; }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: maburcam <mabur.toml> [seconds] [kbps] [out.h265]\n");
    return 2;
  }
  const int seconds = argc > 2 ? std::atoi(argv[2]) : 10;
  const int kbps = argc > 3 ? std::atoi(argv[3]) : 6000;
  if (seconds < 3 || kbps <= 0) {
    std::fprintf(stderr, "error: seconds must be at least 3 and kbps above 0\n");
    return 2;
  }
  mabur::Config cfg;
  try {
    cfg = mabur::load_config(argv[1]);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  FILE* out = nullptr;
  if (argc > 4 && !(out = std::fopen(argv[4], "wb"))) {
    std::perror(argv[4]);
    return 1;
  }

  const long mem0 = meminfo_kb("MemAvailable"), cma0 = meminfo_kb("CmaFree");
  VencCallbacks cb{};
  cb.on_fault = on_fault;
  if (venc_core_start(&cfg.venc.core, &cb) != 0) return 1;
  venc_frame_ring_t* ring = venc_frame_ring_attach(VENC_RING_NAME);
  if (!ring || venc_set_bitrate_kbps(kbps) != 0) {
    std::fprintf(stderr, "ERROR: %s\n", ring ? "bitrate refused" : "no frame ring");
    venc_core_stop();
    return 1;
  }

  std::printf("  s   fps  kbps  key base drop  enc ms avg/max  gap ms max\n");
  std::vector<uint8_t> buf(ring->slot_data_size);
  Tally total, sec;
  // The first second is start-up: shown, not judged.
  const uint64_t t0 = wb_monotonic_us();
  uint64_t tick = t0, measured_us = 0;
  double cpu0 = 0;
  uint32_t last_pts = 0;
  bool have_pts = false, write_ok = true;
  for (int s = 0; s < seconds && !g_fault;) {
    uint32_t len = 0;
    if (venc_frame_ring_read_wait(ring, buf.data(), static_cast<uint32_t>(buf.size()), &len,
                                  100) == 0 &&
        len > sizeof(VencFrameMeta)) {
      VencFrameMeta m;
      std::memcpy(&m, buf.data(), sizeof m);
      const uint32_t n = len - static_cast<uint32_t>(sizeof m);
      (m.flags & VENC_FRAME_FLAG_IDR       ? sec.idr
       : m.flags & VENC_FRAME_FLAG_ENHANCE ? sec.droppable
                                           : sec.base)++;
      sec.bytes += n;
      sec.enc_sum += m.enc_us;
      if (m.enc_us > sec.enc_max) sec.enc_max = m.enc_us;
      if (have_pts && m.pts - last_pts > sec.gap_max) sec.gap_max = m.pts - last_pts;
      last_pts = m.pts;
      have_pts = true;
      if (out && std::fwrite(buf.data() + sizeof m, 1, n, out) != n) write_ok = false;
    }
    const uint64_t now = wb_monotonic_us();
    if (now - tick < 1000000) continue;
    const double dt = static_cast<double>(now - tick) / 1e6;
    const unsigned f = sec.frames();
    std::printf("%3d %5.1f %5.0f %4u %4u %4u  %6.1f / %-6.1f  %6.1f\n", ++s, f / dt,
                static_cast<double>(sec.bytes) * 8 / 1000 / dt, sec.idr, sec.base, sec.droppable,
                f ? static_cast<double>(sec.enc_sum) / f / 1000 : 0.0, sec.enc_max / 1000.0,
                sec.gap_max / 1000.0);
    std::fflush(stdout);
    if (s == 1) {
      cpu0 = cpu_s();
    } else {
      total.idr += sec.idr;
      total.base += sec.base;
      total.droppable += sec.droppable;
      measured_us += now - tick;
    }
    sec = Tally{};
    tick = now;
    if (s == seconds / 2) venc_request_idr();
  }
  const double cpu = measured_us ? (cpu_s() - cpu0) * 1e8 / static_cast<double>(measured_us) : 0;
  VencStats st{};
  venc_get_stats(&st);
  std::printf("cpu %.0f %% of the core, free memory %ld -> %ld kB, free camera memory %ld -> %ld kB\n",
              cpu, mem0, meminfo_kb("MemAvailable"), cma0, meminfo_kb("CmaFree"));
  venc_frame_ring_destroy(ring);
  venc_core_stop();
  if (out && std::fclose(out) != 0) write_ok = false;

  bool ok = !g_fault;
  const auto check = [&ok](bool good, const char* what) {
    std::printf("%s  %s\n", good ? "ok  " : "FAIL", what);
    ok = ok && good;
  };
  const double fps = measured_us ? total.frames() * 1e6 / static_cast<double>(measured_us) : 0;
  const double want = cfg.venc.core.fps;
  std::printf("measured %.2f fps, asked for %.0f\n", fps, want);
  check(fps > want * 0.98 && fps < want * 1.02, "frame rate within 2 %");
  if (cfg.venc.core.ref_base != 0) {
    const unsigned p = total.base + total.droppable;
    check(p && total.droppable * 100 > p * 45 && total.droppable * 100 < p * 55,
          "every other frame is droppable");
  }
  check(total.idr > 0, "a key frame came when asked for");
  check(st.full_drops == 0, "no frame lost in the ring");
  if (out) check(write_ok, "the recording was written");
  return ok ? 0 : 1;
}
