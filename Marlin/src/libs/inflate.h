/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2026 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#pragma once

/**
 * Inflate (RFC 1951, raw deflate) of chunked data: each chunk is whole deflate blocks and ends on a byte
 * boundary, as zlib's deflate() with Z_SYNC_FLUSH ends them. So nothing is left over between chunks but the
 * last 2^MAX_W bytes of output, for the back-references of the next chunks, and a chunk is decoded in one call.
 * Data deflated with a window up to 2^MAX_W bytes decodes (zlib's windowBits); a longer distance is bad data.
 *
 * Huffman codes of up to FAST bits are decoded with one table lookup; longer ones (rare) bit by bit.
 */
#include <stdint.h>
#include <stddef.h>
#include <string.h>

template<uint8_t MAX_W>
struct Inflate {
  static_assert(MAX_W >= 9 && MAX_W <= 15, "deflate windows are 9 to 15 bits");
  static constexpr uint32_t WINDOW = 1u << MAX_W;

  void reset() { pos = 0; filled = false; }

  // Decode a chunk in[0..n). put(p, len) takes the output, in pieces, and returns false on a write error.
  // Returns false on a write error or bad data.
  template<typename Put>
  bool chunk(const uint8_t *in, const size_t n, Put &&put) {
    Bits b{in, in + n};
    uint32_t done = pos;  // output up to here went to put()
    for (;;) {
      if (b.at_end()) break;
      const uint32_t final_block = b.get(1), type = b.get(2);
      if (type == 0) {             // stored
        b.to_byte();
        const uint32_t len = b.get(16);
        if (b.get(16) != (~len & 0xFFFF)) return false;
        for (uint32_t i = 0; i < len; i++) {
          if (b.past_end()) return false;
          if (!out(b.get(8), done, put)) return false;
        }
      }
      else if (type == 3) return false;
      else {
        if (type == 1) fixed_tables(); else if (!dynamic_tables(b)) return false;
        for (;;) {
          const int sym = decode(b, lit_fast, LIT_FAST, lit_slow);
          if (sym < 256) {
            if (sym < 0 || b.past_end()) return false;  // past the end, zeros could decode as literals for ever
            if (!out(uint8_t(sym), done, put)) return false;
            continue;
          }
          if (sym == 256) break;
          if (sym > 285) return false;
          const uint32_t len = LEN_BASE[sym - 257] + b.get(LEN_EXTRA[sym - 257]);
          const int ds = decode(b, dist_fast, DIST_FAST, dist_slow);
          if (ds < 0 || ds > 29) return false;
          const uint32_t dist = DIST_BASE[ds] + b.get(DIST_EXTRA[ds]);
          if (b.past_end() || dist > WINDOW || (!filled && dist > pos)) return false;  // a larger window, or before the first byte
          uint32_t from = (pos - dist) & (WINDOW - 1);
          for (uint32_t i = 0; i < len; i++) {
            if (!out(window[from], done, put)) return false;
            from = (from + 1) & (WINDOW - 1);
          }
        }
      }
      if (b.past_end()) return false;
      if (final_block) { b.to_byte(); break; }
    }
    if (!b.at_end()) return false;
    return pos == done || put(window + done, pos - done);
  }

private:
  static constexpr uint8_t LIT_FAST = 10, DIST_FAST = 9, CL_FAST = 7;

  // LSB-first bit reader; past the end it reads zeros, and past_end() says so
  struct Bits {
    const uint8_t *p, *end;
    uint32_t bits = 0, count = 0;
    void fill() { while (count <= 24) { bits |= uint32_t(p < end ? *p : 0) << count; p++; count += 8; } }
    uint32_t get(const uint8_t k) {
      if (count < k) fill();
      const uint32_t v = bits & ((1u << k) - 1);
      bits >>= k; count -= k;
      return v;
    }
    void to_byte() { const uint8_t k = count & 7; bits >>= k; count -= k; }
    // bits taken beyond the end of the input (negative: bits left)
    ptrdiff_t over() const { return (p - end) * 8 - ptrdiff_t(count); }
    bool past_end() const { return over() > 0; }
    bool at_end() const { return over() == 0; }
  };

  // a Huffman code: the fast table maps the next FAST bits to (symbol << 4 | length), 0 for a longer code;
  // the canonical order (count per length, symbols by code) decodes the longer ones
  struct Slow { uint16_t count[16], symbol[288]; };

  static int decode(Bits &b, const uint16_t *fast, const uint8_t fast_bits, const Slow &s) {
    if (b.count < 15) b.fill();
    const uint16_t e = fast[b.bits & ((1u << fast_bits) - 1)];
    if (e) { const uint8_t len = e & 15; b.bits >>= len; b.count -= len; return e >> 4; }
    int code = 0, first = 0, index = 0;
    for (uint8_t len = 1; len <= 15; len++) {
      code |= b.bits & 1; b.bits >>= 1; b.count--;
      const int count = s.count[len];
      if (code - first < count) return s.symbol[index + code - first];
      index += count; first = (first + count) << 1; code <<= 1;
    }
    return -1;
  }

  static bool build(const uint8_t *lens, const uint16_t num, uint16_t *fast, const uint8_t fast_bits, Slow &s) {
    memset(s.count, 0, sizeof(s.count));
    for (uint16_t i = 0; i < num; i++) s.count[lens[i]]++;
    s.count[0] = 0;
    int left = 1;
    for (uint8_t len = 1; len <= 15; len++) { left = (left << 1) - s.count[len]; if (left < 0) return false; }  // too many codes
    uint16_t offs[16], next[16];
    offs[1] = 0; next[1] = 0;
    for (uint8_t len = 1; len < 15; len++) { offs[len + 1] = offs[len] + s.count[len]; next[len + 1] = (next[len] + s.count[len]) << 1; }
    memset(fast, 0, sizeof(uint16_t) << fast_bits);
    for (uint16_t sym = 0; sym < num; sym++) {
      const uint8_t len = lens[sym];
      if (!len) continue;
      s.symbol[offs[len]++] = sym;
      const uint16_t code = next[len]++;
      if (len > fast_bits) continue;
      uint16_t rev = 0;                                   // the code's bits come LSB first in the stream
      for (uint8_t i = 0; i < len; i++) rev |= ((code >> i) & 1) << (len - 1 - i);
      for (uint32_t i = rev; i < (1u << fast_bits); i += 1u << len) fast[i] = uint16_t(sym << 4 | len);
    }
    return true;
  }

  void fixed_tables() {
    uint8_t lens[288 + 30];
    memset(lens, 8, 144); memset(lens + 144, 9, 112); memset(lens + 256, 7, 24); memset(lens + 280, 8, 8);
    memset(lens + 288, 5, 30);
    build(lens, 288, lit_fast, LIT_FAST, lit_slow);
    build(lens + 288, 30, dist_fast, DIST_FAST, dist_slow);
  }

  bool dynamic_tables(Bits &b) {
    static const uint8_t ORDER[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
    const uint16_t hlit = b.get(5) + 257, hdist = b.get(5) + 1, hclen = b.get(4) + 4;
    if (hlit > 286 || hdist > 30) return false;
    uint8_t lens[288 + 32] = { 0 };
    for (uint8_t i = 0; i < hclen; i++) lens[ORDER[i]] = b.get(3);
    // the code length code goes in the distance tables for now: they are built after it is used
    if (!build(lens, 19, dist_fast, CL_FAST, dist_slow)) return false;
    memset(lens, 0, 19);
    for (uint16_t i = 0; i < hlit + hdist;) {
      const int sym = decode(b, dist_fast, CL_FAST, dist_slow);
      if (sym < 0 || b.past_end()) return false;
      if (sym < 16) { lens[i++] = uint8_t(sym); continue; }
      uint8_t v = 0; uint16_t rep;
      if (sym == 16) { if (!i) return false; v = lens[i - 1]; rep = 3 + b.get(2); }
      else if (sym == 17) rep = 3 + b.get(3);
      else rep = 11 + b.get(7);
      if (i + rep > hlit + hdist) return false;
      while (rep--) lens[i++] = v;
    }
    if (!lens[256]) return false;  // no end of block
    // the distance lengths follow the literal/length ones: move them up to their own place
    uint8_t dl[30];
    memcpy(dl, lens + hlit, hdist); memset(dl + hdist, 0, 30 - hdist);
    memset(lens + hlit, 0, 288 - hlit);
    return build(lens, 288, lit_fast, LIT_FAST, lit_slow) && build(dl, 30, dist_fast, DIST_FAST, dist_slow);
  }

  // one output byte into the window; at the window's end, what is not out yet goes out
  template<typename Put>
  bool out(const uint8_t c, uint32_t &done, Put &put) {
    window[pos++] = c;
    if (pos < WINDOW) return true;
    pos = 0; filled = true;
    const bool ok = put(window + done, WINDOW - done);
    done = 0;
    return ok;
  }

  static constexpr uint16_t LEN_BASE[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
  static constexpr uint8_t LEN_EXTRA[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
  static constexpr uint16_t DIST_BASE[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577 };
  static constexpr uint8_t DIST_EXTRA[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };

  uint8_t window[WINDOW];  // the last output
  uint32_t pos;            // where the next output byte goes
  bool filled;             // the window went round once: any distance up to WINDOW is fine
  uint16_t lit_fast[1 << LIT_FAST], dist_fast[1 << DIST_FAST];
  Slow lit_slow, dist_slow;
};
