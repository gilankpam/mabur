#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
namespace mabur {

// Hard cap on one SBI body (one injected air frame's payload). No 802.11
// constant enforces this in code — the chip accepts well past the 2304B
// MSDU nominal via injection. An earlier 2900 B cap came from the
// symbol-size sweep, where a 3207 B body lost 61.6% of frames whole
// (docs/findings/2026-07-25-fec-symbol-size-328.md). No register explains
// that loss (GS RX packet limit 12 kB, HT MPDU max 3839 B) and it predates
// A-MPDU, so the cap is the HT MPDU ceiling — 3839 B less the 24 B MAC
// header and 4 B FCS = 3811 B on air, which by the guard's formula below
// (which under-counts by 13 + 2*bpb) is 3760 — to let the bench re-test
// 9/10-block bodies. Bodies beyond 2900 B are UNPROVEN on air until that
// test reports.
//
// NOTE: the config-load guard that enforces this (drone/src/config.cpp)
// measures only bpb*(kSwHeaderLen + symbol_size) — the per-block SW-header
// envelope — NOT the real air body. It excludes the 13B SBI header (11B
// before ver 2's air_ms field) and the 2B per-block CRC that SbiPacker
// actually adds on top, so the true body size is 13 + bpb*(16 + symbol_size)
// — 13 + 2*bpb bytes more than what the guard computes (45B at bpb 16). The
// 2900 constant carries slack for exactly this gap: proven bodies on air
// measured 2887B actual against a 2848B-by-the-guard-formula config,
// comfortably under 2900 either way (deployed geometry: 13 + 4*(16+332) =
// 1405 B).
inline constexpr int kMaxBodyBytes = 3760;

// Sub-Block Integrity (SBI) framing constants. Byte-exact port of devourer's
// tools/precoder/fec_subblock.py (SBI_MAGIC, SBI_HDR_LEN, SBI_HDR_STRUCT
// "<HBBHBHHH" = MAGIC, VER, STREAM_ID, BLOCK_PAYLOAD, N_BLOCKS, Q_MS, ENC_US,
// AIR_MS).
constexpr uint16_t SBI_MAGIC = 0xF5B0;
constexpr int SBI_HDR_LEN = 13;
constexpr uint8_t SBI_VER = 2;  // ver 0 (7-byte) and ver 1 (11-byte, no air_ms)
                                // are hard-rejected: the flag-day mismatch must
                                // be loud, not a silently misparsed layout
constexpr int SBI_Q_MS_OFF = 7;    // u16 LE: TxQueue wait, ms, saturating
constexpr int SBI_ENC_US_OFF = 9;  // u16 LE: encoder latency, µs, saturating
constexpr int SBI_AIR_MS_OFF = 11; // u16 LE: drone air-clock backlog at the
                                   // AU's arrival, ms, saturating;
                                   // 0 = unknown / probe body
// Post-hoc patchers for the three duration fields. The header sits OUTSIDE
// the FEC envelopes and per-block CRCs — that is the only reason a
// submit-time measurement can exist on this wire; everything inside the
// envelope is frozen at encode time.
void sbi_set_q_ms(uint8_t* body, size_t len, uint16_t ms);
void sbi_set_enc_us(uint8_t* body, size_t len, uint16_t us);
void sbi_set_air_ms(uint8_t* body, size_t len, uint16_t ms);

// Reserved SBI stream_id for the MSP DisplayPort OSD side-channel (video uses
// 0..3). Bodies tagged with this id route to the GS MspSink, not the video
// decoder.
constexpr uint8_t kMspStreamId = 4;

// Reserved SBI stream_id for the probe stream: a
// video-body-sized canary at the candidate rung's MCS, one per enh AU.
// Routed to the GS ProbeTrack, never the video decoder.
constexpr uint8_t kProbeStreamId = 5;

// Retransmit mark (fec-nack): bit 7 of the SBI stream_id
// byte. A body the drone re-sent on a T_NACK carries it; routing and the
// per-layer decoder read the low 7 bits, the decoder's accounting and the
// latency anchor read the bit. Header layout and SBI_VER unchanged.
constexpr uint8_t kSbiRetxMark = 0x80;
constexpr uint8_t kSbiStreamIdMask = 0x7F;

// Packs fixed-size FEC envelopes into SBI radio bodies, each sub-block
// guarded by its own CRC16-CCITT so a corrupted body still yields its
// surviving sub-blocks as usable symbols. Byte-exact port of
// devourer/tools/precoder/fec_subblock.py's SubBlockPacker (crc_bytes fixed
// at 2, matching the default used throughout the precoder toolchain).
//
// Wire body: header <u16 MAGIC LE, u8 ver, u8 stream_id, u16 block_payload
// LE, u8 n_blocks, u16 q_ms LE, u16 enc_us LE, u16 air_ms LE> followed by,
// per accumulated envelope, <u16 crc16_ccitt(payload) LE, payload>.
class SbiPacker {
 public:
  SbiPacker(int block_payload, int blocks_per_body, uint8_t stream_id);

  // Feeds one fixed-size FEC envelope in. Returns a freshly completed body
  // once blocks_per_body envelopes have accumulated (zero or more bodies;
  // in practice at most one per call). A deviation from the Python
  // reference: an envelope whose length != block_payload just returns
  // empty, instead of raising (hot path can't throw).
  std::vector<std::vector<uint8_t>> add(const uint8_t* env, size_t len);

  // Emits a short final body with whatever envelopes are pending. Returns
  // empty if nothing is pending.
  std::vector<std::vector<uint8_t>> flush();

  // Single-body forms of add/flush for the hot path (copy/alloc diet): the
  // body is built in place as envelopes arrive — header at the first
  // envelope, CRC + payload appended per envelope — and handed out by move
  // when the group completes. Same bytes as add/flush (test_sbi pins it);
  // empty result = no body this call. add/flush are wrappers over these.
  std::vector<uint8_t> add_one(const uint8_t* env, size_t len);
  std::vector<uint8_t> flush_one();

  // Per-block wire size: crc16 (2 bytes) + block_payload.
  int block_stride() const;

 private:
  void begin_body();
  std::vector<uint8_t> take_body();

  int block_payload_;
  int blocks_per_body_;
  uint8_t stream_id_;
  std::vector<uint8_t> body_;  // in-progress body: header + n_pending_ blocks
  int n_pending_ = 0;
};

// Receiver-side split of a radio body into CRC-surviving sub-blocks. Port of
// fec_subblock.py's unpack(): block_payload comes from the receiver's CONFIG
// and is authoritative — the body's header is sanity-checked (header_ok) but
// never trusted to drive partitioning, so a corrupted header cannot desync
// the scan. Works identically on clean and kept-corrupt bodies.
struct SbiUnpackResult {
  std::vector<std::vector<uint8_t>> survivors;  // CRC-valid sub-block payloads
  int n_blocks = 0;                             // sub-blocks scanned
  int n_failed = 0;                             // CRC-mismatched (erasures)
  bool header_ok = false;
  uint8_t stream_id = 0;                        // 0 when the header is short; low 7 bits
  bool retx = false;                            // kSbiRetxMark was set
  uint16_t q_ms = 0;                            // TxQueue wait, ms; 0 = unknown
  uint16_t enc_us = 0;                          // encoder latency, µs; 0 = unknown
  uint16_t air_ms = 0;  // drone air-clock backlog, ms; 0 = unknown
};
SbiUnpackResult sbi_unpack(const uint8_t* body, size_t len, int block_payload);

// SBI STREAM_ID peek for routing (fixed 13-byte header, independent of
// block_payload), or -1 on a short/bad-magic/bad-version header. A corrupt
// header may misroute a body, but the wrong stream's decoder then rejects
// the mismatched sub-blocks — a dropped body, never a mis-decode.
int sbi_peek_stream_id(const uint8_t* body, size_t len);

// The header's block_payload, or -1 where sbi_peek_stream_id returns -1.
int sbi_peek_block_payload(const uint8_t* body, size_t len);

}  // namespace mabur
