"""Pure-Python reference for mabur's sliding-window FEC (sw_wire.h /
sw_encoder.cpp / sw_decoder.cpp). This is the authority for the frozen wire
contract: gen_vectors.py derives tests/vectors/sw.json from it, and
tools/bench/decode_bodies.py decodes maburd output with it. Deterministic —
no randomness, no time."""
import functools
import struct

M64 = (1 << 64) - 1
SW_MAGIC = 0xF5C1
# magic, q_ms, enc_us, air_ms, crc, sid, flags, symbol_size, seq, window_len, repair_key
SW_HDR = struct.Struct("<HHHHHBBHIBI")
SW_HDR_LEN = 23
SW_CRC_OFF, SW_CRC_FROM = 8, 10   # crc16_ccitt over byte 10 to the symbol's end
FLAG_REPAIR = 0x01
FLAG_FRAME = 0x02    # a frame's packet: window_len = its source count, key = frame_no<<16 | idx<<8 | r
RETX_MARK = 0x80
STREAM_ID_MASK = 0x7F


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack(sid, flags, seq, wl, key, sym):
    """One packet: header (durations zero) + symbol, sealed."""
    pkt = bytearray(SW_HDR.pack(SW_MAGIC, 0, 0, 0, 0, sid, flags, len(sym), seq, wl, key) + bytes(sym))
    struct.pack_into("<H", pkt, SW_CRC_OFF, crc16_ccitt(pkt[SW_CRC_FROM:]))
    return bytes(pkt)


def peek_sid(body):
    """Stream id (low 7 bits), or None on a short or bad-magic header."""
    if len(body) < SW_HDR_LEN or struct.unpack_from("<H", body)[0] != SW_MAGIC:
        return None
    return body[10] & STREAM_ID_MASK


def verify(body):
    """The packet (trailing bytes cut) if it is whole and its checksum holds, else None."""
    if peek_sid(body) is None:
        return None
    n = SW_HDR_LEN + struct.unpack_from("<H", body, 12)[0]
    if n == SW_HDR_LEN or len(body) < n:
        return None
    if struct.unpack_from("<H", body, SW_CRC_OFF)[0] != crc16_ccitt(body[SW_CRC_FROM:n]):
        return None
    return bytes(body[:n])

# --- GF(2^8), primitive polynomial 0x11D (matches mabur::gf) -------------
_EXP = [0] * 512
_LOG = [0] * 256
_x = 1
for _i in range(255):
    _EXP[_i] = _x
    _LOG[_x] = _i
    _x <<= 1
    if _x & 0x100:
        _x ^= 0x11D
for _i in range(255, 512):
    _EXP[_i] = _EXP[_i - 255]


def gf_mul(a, b):
    if a == 0 or b == 0:
        return 0
    return _EXP[_LOG[a] + _LOG[b]]


def gf_inv(a):
    return _EXP[255 - _LOG[a]] if a else 0


def _lincomb(acc, sym, coeff):
    """acc[i] ^= coeff * sym[i] — mirrors mabur::gf::lincomb."""
    for i in range(len(acc)):
        acc[i] ^= gf_mul(coeff, sym[i])


def _splitmix64(state):
    state = (state + 0x9E3779B97F4A7C15) & M64
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M64
    return state, z ^ (z >> 31)


def repair_coeffs(key, n):
    s = key
    out = []
    for _ in range(n):
        s, z = _splitmix64(s)
        out.append((z & 0xFF) % 255 + 1)
    return out


@functools.lru_cache(maxsize=None)
def _rs_skew():
    """skew[j][i]: the subspace polynomial of span{1, 2, .., 2^(j-1)}, scaled
    to be 1 at point 2^j, at point i (rs_fft.cpp)."""
    out = []
    for j in range(8):
        def s(x):
            p = 1
            for u in range(1 << j):
                p = gf_mul(p, x ^ u)
            return p
        n = gf_inv(s(1 << j))
        out.append([gf_mul(s(i), n) for i in range(256)])
    return out


@functools.lru_cache(maxsize=None)
def rs_weights(k, r):
    """The r x k weights of a frame's Reed-Solomon code (rs_fft.h): repair j =
    sum of weights[j][i] * source i. One butterfly layer at a time, where the
    C++ encoder takes two: the same code written twice."""
    m, t = 1, 0
    while m < r:
        m, t = m << 1, t + 1
    if not (k >= 1 and 1 <= r <= 128 and k + m <= 256):
        return None
    skew = _rs_skew()
    rows = [[0] * k for _ in range(r)]
    for i in range(k):                       # the repairs of unit source i are column i
        chunk, pos = divmod(i, m)
        off = (chunk + 1) * m                # the chunk's first point
        v = [0] * m
        v[pos] = 1
        for j in range(t):                   # back to coefficients
            s = 1 << j
            for b in range(0, m, 2 * s):
                for x in range(b, b + s):
                    v[x + s] ^= v[x]
                    v[x] ^= gf_mul(skew[j][b ^ off], v[x + s])
        for j in reversed(range(t)):         # values on points 0..m-1
            s = 1 << j
            for b in range(0, m, 2 * s):
                for x in range(b, b + s):
                    v[x] ^= gf_mul(skew[j][b], v[x + s])
                    v[x + s] ^= v[x]
        for q in range(r):
            rows[q][i] = v[q]
    return rows


class SwEncoder:
    def __init__(self, symbol_size=64, window=128, overhead=0.25, initial_seq=0, sid=0):
        self.ss, self.window, self.overhead, self.sid = symbol_size, window, overhead, sid
        self.ring = []          # last <=window sealed payloads
        self.cur = bytearray()
        self.next_seq = initial_seq
        self.repair_key = 0
        self.credit = 0.0
        self.tail_pending = False

    def _seal(self, out):
        if not self.cur:
            return
        self.cur += bytes(self.ss - len(self.cur))
        out.append(pack(self.sid, 0, self.next_seq, 0, 0, self.cur))
        self.ring.append(bytes(self.cur))
        self.cur = bytearray()
        if len(self.ring) > self.window:
            self.ring.pop(0)
        self.next_seq += 1
        self.tail_pending = True
        self.credit += self.overhead
        while self.credit >= 1.0:
            out.append(self._repair())
            self.credit -= 1.0

    def _repair(self):
        wl = len(self.ring)
        ws = self.next_seq - wl
        key = self.repair_key
        self.repair_key += 1
        acc = bytearray(self.ss)
        for c, sym in zip(repair_coeffs(key, wl), self.ring):
            _lincomb(acc, sym, c)
        self.tail_pending = False
        return pack(self.sid, FLAG_REPAIR, ws, wl, key, acc)

    def add_packet(self, pkt):
        out = []
        if len(pkt) > self.ss - 2:
            return out
        if 2 + len(pkt) > self.ss - len(self.cur):
            self._seal(out)
        self.cur += struct.pack("<H", len(pkt)) + pkt
        return out

    def flush(self):
        out = []
        self._seal(out)
        if self.tail_pending and self.ring:
            out.append(self._repair())
        return out


class SwDecoder:
    """In-order-feed GE decoder (enough for vectors and decode_bodies; the
    C++ decoder additionally handles wrap/reset/expiry)."""

    def __init__(self, symbol_size=64, horizon=0):
        self.ss = symbol_size
        self.horizon = horizon or 10 ** 9
        self.known = {}    # seq -> payload
        self.rows = {}     # pivot seq -> (coeffs dict, payload bytearray)
        self.newest = -1

    def _unpack(self, sym):
        out, pos = [], 0
        while pos + 2 <= self.ss:
            (ln,) = struct.unpack_from("<H", sym, pos)
            if ln == 0 or pos + 2 + ln > self.ss:
                break
            out.append(bytes(sym[pos + 2:pos + 2 + ln]))
            pos += 2 + ln
        return out

    def _insert(self, coeffs, payload, solved):
        while True:
            if not coeffs:
                return
            pivot = min(coeffs)
            if pivot not in self.rows:
                lead = coeffs[pivot]
                if lead != 1:
                    il = gf_inv(lead)
                    coeffs = {s: gf_mul(c, il) for s, c in coeffs.items()}
                    scaled = bytearray(self.ss)
                    _lincomb(scaled, payload, il)
                    payload = scaled
                if len(coeffs) == 1:
                    solved.append((pivot, payload))
                    return
                self.rows[pivot] = (coeffs, payload)
                return
            ec, ep = self.rows[pivot]
            f = coeffs[pivot]
            for s, c in ec.items():
                nv = coeffs.get(s, 0) ^ gf_mul(f, c)
                if nv:
                    coeffs[s] = nv
                else:
                    coeffs.pop(s, None)
            _lincomb(payload, ep, f)

    def _ingest(self, seq, payload, out):
        queue = [(seq, payload)]
        while queue:
            s, p = queue.pop()
            if s in self.known:
                continue
            out += self._unpack(p)
            self.known[s] = bytes(p)
            affected = [(k, v) for k, v in self.rows.items() if s in v[0]]
            for k, (coeffs, rp) in affected:
                del self.rows[k]
                _lincomb(rp, self.known[s], coeffs.pop(s))
                solved = []
                self._insert(coeffs, rp, solved)
                queue += solved

    def add_symbol(self, env):
        out = []
        if len(env) < SW_HDR_LEN:
            return out
        magic, _q, _e, _a, _crc, _sid, flags, ss, seq, wl, key = SW_HDR.unpack_from(env)
        # A symbol may be cut short on the wire: the bytes left out are zero.
        if magic != SW_MAGIC or not 0 < ss <= self.ss or len(env) != SW_HDR_LEN + ss:
            return out
        payload = bytearray(env[SW_HDR_LEN:]) + bytearray(self.ss - ss)
        if not (flags & FLAG_REPAIR):
            if seq in self.known:
                return out
            self.newest = max(self.newest, seq)
            self._ingest(seq, payload, out)
            return out
        self.newest = max(self.newest, seq + wl - 1)
        coeffs = {}
        if flags & FLAG_FRAME:
            w = rs_weights(wl, key & 0xFF)
            if w is None or (key >> 8) & 0xFF >= len(w):
                return out
            cs = w[(key >> 8) & 0xFF]
        else:
            cs = repair_coeffs(key, wl)
        for i, c in enumerate(cs):
            s = seq + i
            if s in self.known:
                _lincomb(payload, self.known[s], c)
            else:
                coeffs[s] = c
        solved = []
        self._insert(coeffs, payload, solved)
        for sv, sym in solved:
            self._ingest(sv, sym, out)
        return out
