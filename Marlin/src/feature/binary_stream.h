/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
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

#include "../inc/MarlinConfig.h"
#include "../sd/cardreader.h"

#define BINARY_STREAM_COMPRESSION

/**
 * On the STM32H7 the D-cache is off, or (STM32H723Vx) on for the flash only, so every load from AXI SRAM
 * (where .bss and the stack are) waits for the bus: ~25 CPU cycles. DTCM answers in 0 wait states, but no
 * DMA reaches it: only for data that only the CPU touches (the packet buffer, the decoder state). The linker script
 * must have a .dtcm section (NOLOAD), so the build flag DTCM_SECTION says it has one.
 */
// The packet buffer may only be there while all data goes through the decode buffers (compression on).
#if defined(STM32H7xx) && defined(DTCM_SECTION) && ENABLED(BINARY_STREAM_COMPRESSION)
  #define BINARY_STREAM_FAST_RAM __attribute__((section(".dtcm")))
#else
  #define BINARY_STREAM_FAST_RAM
#endif

// Copy n bytes a word at a time. newlib-nano's memcpy goes a byte at a time, and with the D-cache off
// each byte is a bus access of its own. The M7 does unaligned word loads and stores (normal memory).
// The optimize attribute keeps GCC from turning the loop back into a memcpy() call.
__attribute__((optimize("no-tree-loop-distribute-patterns")))
static inline void binary_stream_copy(uint8_t *dst, const uint8_t *src, size_t n) {
  for (; n >= 8; n -= 8, src += 8, dst += 8) {
    uint32_t w0, w1;
    memcpy(&w0, src, 4); memcpy(&w1, src + 4, 4);
    memcpy(dst, &w0, 4); memcpy(dst + 4, &w1, 4);
  }
  while (n--) *dst++ = *src++;
}

#if ENABLED(BINARY_STREAM_COMPRESSION)
  #if ENABLED(BINARY_FILE_TRANSFER_GCODE_DELTA)
    // G-code as templates and number differences (libs/gcode_delta.h): about 10 times smaller. It makes its lines in
    // the buffer that fills, which needs room for the rest of the last one.
    #include "../libs/gcode_delta.h"
    #define BINARY_STREAM_MARGIN GCodeDelta::MARGIN
  #else
    #define BINARY_STREAM_MARGIN 0
  #endif
  // STM32 (and others?) require a word-aligned buffer for SD card transfers via DMA.
  // Two buffers in turn when the SD driver writes in the background: one fills while the other goes out.
  #ifdef SDIO_DEFERRED_WRITES
    #define BINARY_STREAM_DECODE_BUFFERS 2
    #define BINARY_STREAM_DEFER_SD  // all data goes through these buffers, so the SD writes may be deferred
  #else
    #define BINARY_STREAM_DECODE_BUFFERS 1
  #endif
  // Several blocks: the SD card gets them in one multi-block write (see BINARY_FILE_TRANSFER_SD_BUFFER_SIZE)
  #ifndef BINARY_FILE_TRANSFER_SD_BUFFER_SIZE
    #define BINARY_FILE_TRANSFER_SD_BUFFER_SIZE 512
  #endif
  #if defined(STM32H7xx) && defined(DTCM_SECTION)
    #define BINARY_STREAM_STAGE_SIZE 512  // see below
    #define BINARY_STREAM_BUFFER_MARGIN 0
  #else
    #define BINARY_STREAM_BUFFER_MARGIN BINARY_STREAM_MARGIN
  #endif
  static __attribute__((aligned(8))) uint8_t decode_buffers[BINARY_STREAM_DECODE_BUFFERS][BINARY_FILE_TRANSFER_SD_BUFFER_SIZE + BINARY_STREAM_BUFFER_MARGIN] = {};
  static uint8_t *decode_buffer = decode_buffers[0];  // the one that fills
  static constexpr size_t decode_size = BINARY_FILE_TRANSFER_SD_BUFFER_SIZE;
  // Decoded G-code comes a line at a time, of any length. On the STM32H7 the lines are put together in DTCM first, and
  // go to the decode buffer in whole aligned blocks: there each unaligned word costs two slow bus accesses, not one.
  #ifdef BINARY_STREAM_STAGE_SIZE  // the decode buffer is a multiple of it
    typedef uint64_t __attribute__((may_alias)) stage_word;
    static BINARY_STREAM_FAST_RAM stage_word stage[(BINARY_STREAM_STAGE_SIZE + BINARY_STREAM_MARGIN + 7) / 8];
    static BINARY_STREAM_FAST_RAM uint16_t staged;  // bytes in it. Used for every line
  #endif
  // card.write() returns the count as int16_t: 32 KB comes back as -32768, so only -1 means an error
  static_assert(WITHIN(BINARY_FILE_TRANSFER_SD_BUFFER_SIZE, 512, 32768) && BINARY_FILE_TRANSFER_SD_BUFFER_SIZE % 512 == 0,
    "BINARY_FILE_TRANSFER_SD_BUFFER_SIZE must be 512 to 32768, a multiple of 512");
  #include "../libs/heatshrink/heatshrink_decoder.h"
  static BINARY_STREAM_FAST_RAM heatshrink_decoder hsd;
  #if ENABLED(BINARY_FILE_TRANSFER_GCODE_DELTA)
    static BINARY_STREAM_FAST_RAM GCodeDelta gcode_delta;
  #endif
#endif

#if ENABLED(BINARY_FILE_TRANSFER_SPI)
  #include "../HAL/STM32/SpiRxDma.h"
#endif

class SDFileTransferProtocol  {
public:
  // 0.2: bit 1 of OPEN's compression byte: G-code delta data (libs/gcode_delta.h). A build without it refuses that, and says so
  static const uint16_t VERSION_MAJOR = 0, VERSION_MINOR = TERN(BINARY_STREAM_COMPRESSION, 2, 1), VERSION_PATCH = 0, TIMEOUT = 10000, IDLE_PERIOD = 1000;

private:
  struct Packet {
    struct [[gnu::packed]] Open {
      static bool validate(char *buffer, size_t length) {
        return (length > sizeof(Open) && buffer[length - 1] == '\0');
      }
      static Open& decode(char *buffer) {
        data = &buffer[2];
        return *reinterpret_cast<Open*>(buffer);
      }
      bool compression_enabled() { return compression & 0x1; }
      bool gcode_delta() { return compression & 0x2; }
      bool dummy_transfer() { return dummy & 0x1; }
      static char* filename() { return data; }
      private:
        uint8_t dummy, compression;
        static char* data;  // variable length strings complicate things
    };
  };

  static bool file_open(char *filename) {
    if (!dummy_transfer) {
      was_mounted = card.isMounted();   // Leave the media as it was when the transfer ends
      if (!was_mounted) card.mount();   // mount() starts the card again, which takes some 50 ms
      card.openFileWrite(filename);
      if (!card.isFileOpen()) return false;
    }
    transfer_active = true;
    data_waiting = 0;
    // only a real transfer: file_close() switches it off in the same case
    TERN_(BINARY_STREAM_DEFER_SD, if (!dummy_transfer) SDIO_DeferWrites(true));
    #if ENABLED(BINARY_STREAM_COMPRESSION)
      #ifdef BINARY_STREAM_STAGE_SIZE
        staged = 0;
      #endif
      heatshrink_decoder_reset(&hsd);
      #if ENABLED(BINARY_FILE_TRANSFER_GCODE_DELTA)
        #ifdef BINARY_STREAM_STAGE_SIZE
          gcode_delta.reset(reinterpret_cast<uint8_t*>(stage), BINARY_STREAM_STAGE_SIZE);
        #else
          gcode_delta.reset(decode_buffer, decode_size);
        #endif
      #endif
    #endif
    return true;
  }

  #if ENABLED(BINARY_STREAM_COMPRESSION)
    // Write the buffer that filled, and fill the other one next. With deferred SD writes the card
    // takes this one while the next fills; the SD driver waits for it before any other access.
    static bool write_buffer() {
      if (!dummy_transfer && card.write(decode_buffer, data_waiting) == -1) return false;
      data_waiting = 0;
      #if BINARY_STREAM_DECODE_BUFFERS > 1
        decode_buffer = decode_buffers[decode_buffer == decode_buffers[0]];
      #endif
      return true;
    }

    #ifdef BINARY_STREAM_STAGE_SIZE
      // What is in the stage to the decode buffer. Before this only whole stages went there, so it is aligned.
      __attribute__((optimize("no-tree-loop-distribute-patterns")))
      static bool write_stage() {
        stage_word *to = reinterpret_cast<stage_word*>(&decode_buffer[data_waiting]);
        const stage_word *from = stage;
        for (size_t n = (staged + 31U) / 32; n--; to += 4, from += 4) {
          to[0] = from[0]; to[1] = from[1]; to[2] = from[2]; to[3] = from[3];
        }
        data_waiting += staged;
        staged = 0;
        return data_waiting < decode_size || write_buffer();
      }
    #endif

    // Data for the file as it is, into the decode buffer: the SD card gets whole multi-block writes, not one
    // small write per packet
    static bool buffer_write(const uint8_t *p, size_t len) {
      #ifdef BINARY_STREAM_STAGE_SIZE
        while (len) {
          const size_t k = _MIN(len, size_t(BINARY_STREAM_STAGE_SIZE) - staged);
          binary_stream_copy(reinterpret_cast<uint8_t*>(stage) + staged, p, k);
          staged += k; p += k; len -= k;
          if (staged == BINARY_STREAM_STAGE_SIZE && !write_stage()) return false;
        }
        return true;
      #endif
      while (len) {
        const size_t k = _MIN(len, decode_size - data_waiting);
        binary_stream_copy(&decode_buffer[data_waiting], p, k);
        data_waiting += k; p += k; len -= k;
        if (data_waiting == decode_size && !write_buffer()) return false;
      }
      return true;
    }
  #endif

  #if ENABLED(BINARY_FILE_TRANSFER_GCODE_DELTA)
    // The G-code delta decoder made n bytes in its buffer. Returns the buffer for the next ones, nullptr on a write error.
    static uint8_t* gcode_delta_out(const size_t n) {
      #ifdef BINARY_STREAM_STAGE_SIZE
        staged = n;
        return write_stage() ? reinterpret_cast<uint8_t*>(stage) : nullptr;
      #else
        data_waiting = n;
        return data_waiting < decode_size || write_buffer() ? decode_buffer : nullptr;
      #endif
    }
  #endif

  static bool file_write(char *buffer, const size_t length) {
    #if ENABLED(BINARY_STREAM_COMPRESSION)
      const uint8_t * const in = reinterpret_cast<const uint8_t*>(buffer);
      TERN_(BINARY_FILE_TRANSFER_GCODE_DELTA, if (delta) return gcode_delta.decode(in, length, gcode_delta_out));
      if (compression) {
        size_t total_processed = 0, processed_count = 0;
        HSD_poll_res presult;

        while (total_processed < length) {
          heatshrink_decoder_sink(&hsd, reinterpret_cast<uint8_t*>(&buffer[total_processed]), length - total_processed, &processed_count);
          total_processed += processed_count;
          do {
            presult = heatshrink_decoder_poll(&hsd, &decode_buffer[data_waiting], decode_size - data_waiting, &processed_count);
            data_waiting += processed_count;
            if (data_waiting == decode_size && !write_buffer()) return false;
          } while (presult == HSDR_POLL_MORE);
        }
        return true;
      }
      return buffer_write(in, length);
    #else
      return (dummy_transfer || card.write(buffer, length) >= 0);
    #endif
  }

  static bool file_close() {
    // G-code delta data that stops inside a line is broken: no file
    if (TERN0(BINARY_FILE_TRANSFER_GCODE_DELTA, delta && !gcode_delta.finish(gcode_delta_out))) { transfer_abort(); return false; }
    if (!dummy_transfer) {
      #if ENABLED(BINARY_STREAM_COMPRESSION)
        // flush any buffered data
        #ifdef BINARY_STREAM_STAGE_SIZE
          if (staged) write_stage();  // less than a whole one: the write follows below
        #endif
        if (data_waiting && !write_buffer()) { TERN_(BINARY_STREAM_DEFER_SD, SDIO_DeferWrites(false)); return false; }
      #endif
      // the last deferred write has to be on the card before the file is closed
      #if ENABLED(BINARY_STREAM_DEFER_SD)
        if (!SDIO_DeferWrites(false)) return false;
      #endif
      card.closefile();
      if (!was_mounted) card.release();
    }
    transfer_active = false;
    return true;
  }

  // Whether this build decodes the data OPEN asks for
  static bool format_ok() {
    #if DISABLED(BINARY_FILE_TRANSFER_GCODE_DELTA)
      if (delta) { SERIAL_ECHO_MSG("Binary transfer: G-code delta needs BINARY_FILE_TRANSFER_GCODE_DELTA"); return false; }
    #endif
    return !(delta && compression);
  }

  static void transfer_abort() {
    TERN_(BINARY_STREAM_DEFER_SD, SDIO_DeferWrites(false));
    if (!dummy_transfer) {
      card.closefile();
      card.removeFile(card.filename);
      if (!was_mounted) card.release();
    }
    transfer_active = false;
    return;
  }

  enum class FileTransfer : uint8_t { QUERY, OPEN, CLOSE, WRITE, ABORT };

  static size_t data_waiting, idle_timeout;
  static TDelay<TIMEOUT> transfer_timeout;
  static bool transfer_active, dummy_transfer, compression, delta, was_mounted;

public:

  // The host is gone: close an unfinished file (it is removed)
  static void end() { if (transfer_active) transfer_abort(); }

  static void idle() {
    // If a transfer is interrupted and a file is left open, abort it after TIMEOUT ms
    static TDelay<IDLE_PERIOD> idle_timeout;
    const uint16_t ms = millis16();
    if (transfer_active && idle_timeout.elapsed(ms)) {
      idle_timeout.prime(ms);
      if (transfer_timeout.elapsed(ms)) transfer_abort();
    }
  }

  static void process(uint8_t packet_type, char *buffer, const uint16_t length) {
    transfer_timeout.prime();
    switch (static_cast<FileTransfer>(packet_type)) {
      case FileTransfer::QUERY:
        SERIAL_ECHO(F("PFT:version:"), VERSION_MAJOR, C('.'), VERSION_MINOR, C('.'), VERSION_PATCH);
        #if ENABLED(BINARY_STREAM_COMPRESSION)
          SERIAL_ECHOLN(F(":compression:heatshrink,"), HEATSHRINK_STATIC_WINDOW_BITS, C(','), HEATSHRINK_STATIC_LOOKAHEAD_BITS);
        #else
          SERIAL_ECHOLNPGM(":compression:none");
        #endif
        break;
      case FileTransfer::OPEN:
        // Opening a file for writing ends a print from the media (CardReader has one file), so a print
        // that runs or is paused keeps the media: the upload is refused.
        if (transfer_active || card.isPrinting() || card.isPaused())
          SERIAL_ECHOLNPGM("PFT:busy");
        else {
          if (Packet::Open::validate(buffer, length)) {
            auto packet = Packet::Open::decode(buffer);
            compression = packet.compression_enabled();
            delta = packet.gcode_delta();
            dummy_transfer = packet.dummy_transfer();
            if (format_ok() && file_open(packet.filename())) {
              SERIAL_ECHOLNPGM("PFT:success");
              break;
            }
          }
          SERIAL_ECHOLNPGM("PFT:fail");
        }
        break;
      case FileTransfer::CLOSE:
        if (transfer_active) {
          if (file_close())
            SERIAL_ECHOLNPGM("PFT:success");
          else
            SERIAL_ECHOLNPGM("PFT:ioerror");
        }
        else SERIAL_ECHOLNPGM("PFT:invalid");
        break;
      case FileTransfer::WRITE:
        if (!transfer_active)
          SERIAL_ECHOLNPGM("PFT:invalid");
        else if (!file_write(buffer, length))
          SERIAL_ECHOLNPGM("PFT:ioerror");
        break;
      case FileTransfer::ABORT:
        transfer_abort();
        SERIAL_ECHOLNPGM("PFT:success");
        break;
      default:
        SERIAL_ECHOLNPGM("PTF:invalid");
        break;
    }
  }
};

class BinaryStream {
public:
  enum class Protocol : uint8_t { CONTROL, FILE_TRANSFER };

  enum class ProtocolControl : uint8_t { SYNC = 1, CLOSE };

  enum class StreamState : uint8_t { PACKET_RESET, PACKET_WAIT, PACKET_HEADER, PACKET_DATA, PACKET_FOOTER,
                                     PACKET_PROCESS, PACKET_RESEND, PACKET_TIMEOUT, PACKET_ERROR };

  static const uint16_t PACKET_MAX_WAIT = 500, RX_TIMESLICE = 20, MAX_RETRIES = 0, VERSION_MAJOR = 0, VERSION_MINOR = 1, VERSION_PATCH = 0;

  struct Packet { // 10 byte protocol overhead, ascii with checksum and line number has a minimum of 7 increasing with line

    union Header {
      static constexpr uint16_t header_token = 0xB5AD;
      struct [[gnu::packed]] {
        uint16_t token;       // packet start token
        uint8_t sync;         // stream sync, resend id and packet loss detection
        uint8_t meta;         // 4 bit protocol,
                              // 4 bit packet type
        uint16_t size;        // data length
        uint16_t checksum;    // header checksum
      };
      uint8_t protocol() { return (meta >> 4) & 0xF; }
      uint8_t type() { return meta & 0xF; }
      void reset() { token = 0; sync = 0; meta = 0; size = 0; checksum = 0; }
      uint8_t data[2];
    };

    union Footer {
      struct [[gnu::packed]] {
        uint16_t checksum; // full packet checksum
      };
      void reset() { checksum = 0; }
      uint8_t data[1];
    };

    Header header;
    Footer footer;
    uint32_t bytes_received;
    uint16_t checksum, header_checksum;
    TDelay<PACKET_MAX_WAIT> max_wait;
    char* buffer;

    void reset() {
      header.reset();
      footer.reset();
      bytes_received = 0;
      checksum = 0;
      header_checksum = 0;
      max_wait.prime();
      buffer = nullptr;
    }
  } packet{};

  void reset() {
    sync = 0;
    packet_retries = 0;
    buffer_next_index = 0;
  }

  // fletchers 16 checksum
  uint32_t checksum(uint32_t cs, uint8_t value) {
    const uint16_t cs_low = (((cs & 0xFF) + value) % 255);
    return ((((cs >> 8) + cs_low) % 255) << 8) | cs_low;
  }

  // Where the bytes of the current packet come from. With BINARY_FILE_TRANSFER_SPI a packet comes
  // either by SPI or by serial, and it is picked while waiting for a packet: SPI when it has data.
  // A host that only knows serial still works, and the bytes of one packet never mix.
  #if ENABLED(BINARY_FILE_TRANSFER_SPI)
    bool from_spi = false;
    int src_available() { return from_spi ? spi_rx.available() : SERIAL_IMPL.available(card.transfer_port_index); }
    int src_read() { return from_spi ? spi_rx.read() : SERIAL_IMPL.read(card.transfer_port_index); }
  #else
    int src_available() { return SERIAL_IMPL.available(card.transfer_port_index); }
    int src_read() { return SERIAL_IMPL.read(card.transfer_port_index); }
  #endif

  // read the next byte from the data stream keeping track of
  // whether the stream times out from data starvation
  // takes the data variable by reference in order to return status
  bool stream_read(uint8_t& data) {
    if (stream_state != StreamState::PACKET_WAIT && packet.max_wait.elapsed()) {
      stream_state = StreamState::PACKET_TIMEOUT;
      return false;
    }
    TERN_(BINARY_FILE_TRANSFER_SPI, if (stream_state == StreamState::PACKET_WAIT) from_spi = spi_rx.available() > 0);
    if (src_available() <= 0) return false;
    data = src_read();
    packet.max_wait.prime();
    silence.prime();
    return true;
  }

  template<const size_t buffer_size>
  void receive(char (&buffer)[buffer_size]) {
    uint8_t data = 0;
    const TDelay<RX_TIMESLICE> transfer_window;
    if (!running) { running = true; silence.prime(); }  // M28 B1 has just switched to binary mode

    #if HAS_MEDIA
      PORT_REDIRECT(SERIAL_PORTMASK(card.transfer_port_index));
    #endif

    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Warray-bounds"

    while (transfer_window.pending()) {
      switch (stream_state) {
         /**
          * Data stream packet handling
          */
        case StreamState::PACKET_RESET:
          packet.reset();
          stream_state = StreamState::PACKET_WAIT;
        case StreamState::PACKET_WAIT:
          if (!stream_read(data)) { idle(); return; }  // no active packet so don't wait
          packet.header.data[1] = data;
          if (packet.header.token == packet.header.header_token) {
            packet.bytes_received = 2;
            stream_state = StreamState::PACKET_HEADER;
          }
          else {
            // stream corruption drop data
            packet.header.data[0] = data;
          }
          break;
        case StreamState::PACKET_HEADER:
          if (!stream_read(data)) break;

          packet.header.data[packet.bytes_received++] = data;
          packet.checksum = checksum(packet.checksum, data);

          // header checksum calculation can't contain the checksum
          if (packet.bytes_received == sizeof(Packet::header) - 2)
            packet.header_checksum = packet.checksum;

          if (packet.bytes_received == sizeof(Packet::header)) {
            if (packet.header.checksum == packet.header_checksum) {
              // The SYNC control packet is a special case in that it doesn't require the stream sync to be correct
              if (static_cast<Protocol>(packet.header.protocol()) == Protocol::CONTROL && static_cast<ProtocolControl>(packet.header.type()) == ProtocolControl::SYNC) {
                  SERIAL_ECHOLN(F("ss"), sync, C(','), buffer_size, C(','), VERSION_MAJOR, C('.'), VERSION_MINOR, C('.'), VERSION_PATCH);
                  stream_state = StreamState::PACKET_RESET;
                  break;
              }
              if (packet.header.sync == sync) {
                buffer_next_index = 0;
                packet.bytes_received = 0;
                if (packet.header.size) {
                  stream_state = StreamState::PACKET_DATA;
                  packet.buffer = static_cast<char *>(&buffer[0]); // multipacket buffering not implemented, always allocate whole buffer to packet
                }
                else
                  stream_state = StreamState::PACKET_PROCESS;
              }
              else if (packet.header.sync == sync - 1) {           // ok response must have been lost
                SERIAL_ECHOLNPGM("ok", packet.header.sync);  // transmit valid packet received and drop the payload
                stream_state = StreamState::PACKET_RESET;
              }
              else if (packet_retries) {
                stream_state = StreamState::PACKET_RESET; // could be packets already buffered on flow controlled connections, drop them without ack
              }
              else {
                SERIAL_ECHO_MSG("Datastream packet out of order");
                stream_state = StreamState::PACKET_RESEND;
              }
            }
            else {
              SERIAL_ECHO_MSG("Packet header(", packet.header.sync, "?) corrupt");
              stream_state = StreamState::PACKET_RESEND;
            }
          }
          break;
        case StreamState::PACKET_DATA: {
          // Take every byte that is there at once, with one checksum pass. Per byte, stream_read()
          // costs a timeout check and the port's available(), far more than the byte itself.
          // By SPI the bytes are already in RAM: read them in place, as far as they lie in one piece.
          const uint8_t *src = nullptr;
          const int avail = TERN0(BINARY_FILE_TRANSFER_SPI, from_spi) ? int(TERN0(BINARY_FILE_TRANSFER_SPI, spi_rx.contiguous(src)))
                                                                      : src_available();  // a count, not just "any?"
          if (avail <= 0) {
            if (packet.max_wait.elapsed()) stream_state = StreamState::PACKET_TIMEOUT;
            break;
          }
          const uint16_t want = packet.header.size - packet.bytes_received;
          if (buffer_next_index + want > buffer_size) {
            SERIAL_ECHO_MSG("Datastream packet data buffer overrun");
            stream_state = StreamState::PACKET_ERROR;
            break;
          }
          // checksum()'s Fletcher-16 sums without the modulo per byte: 32 bits hold them up to 5802 bytes
          static_assert(buffer_size <= 5802, "Fletcher-16 sums would overflow");
          const uint16_t n = _MIN(uint16_t(avail), want);
          uint32_t lo = packet.checksum & 0xFF, hi = packet.checksum >> 8;
          uint8_t * const dst = reinterpret_cast<uint8_t*>(&packet.buffer[buffer_next_index]);
          if (src) {
            // The ring is DMA memory, read without the D-cache: one load per word, not per byte.
            uint16_t i = 0;
            for (; i < n && (uintptr_t(src + i) & 3); i++) { const uint8_t d = src[i]; dst[i] = d; lo += d; hi += lo; }
            for (; i + 4 <= n; i += 4) {
              const uint32_t w = *reinterpret_cast<const uint32_t*>(src + i);
              memcpy(dst + i, &w, 4);  // dst may be unaligned: one str on the M7
              lo += w & 0xFF;         hi += lo;
              lo += (w >> 8) & 0xFF;  hi += lo;
              lo += (w >> 16) & 0xFF; hi += lo;
              lo += w >> 24;          hi += lo;
            }
            for (; i < n; i++) { const uint8_t d = src[i]; dst[i] = d; lo += d; hi += lo; }
            TERN_(BINARY_FILE_TRANSFER_SPI, spi_rx.consume(n));
          }
          else
            for (uint16_t i = 0; i < n; i++) {
              const uint8_t d = src_read();
              dst[i] = d; lo += d; hi += lo;
            }
          packet.checksum = uint16_t(((hi % 255) << 8) | (lo % 255));
          packet.bytes_received += n;
          buffer_next_index += n;
          packet.max_wait.prime();

          if (packet.bytes_received == packet.header.size) {
            stream_state = StreamState::PACKET_FOOTER;
            packet.bytes_received = 0;
          }
          break;
        }
        case StreamState::PACKET_FOOTER:
          if (!stream_read(data)) break;

          packet.footer.data[packet.bytes_received++] = data;
          if (packet.bytes_received == sizeof(Packet::footer)) {
            if (packet.footer.checksum == packet.checksum) {
              stream_state = StreamState::PACKET_PROCESS;
            }
            else {
              SERIAL_ECHO_MSG("Packet(", packet.header.sync, ") payload corrupt");
              stream_state = StreamState::PACKET_RESEND;
            }
          }
          break;
        case StreamState::PACKET_PROCESS:
          sync++;
          packet_retries = 0;
          bytes_received += packet.header.size;

          SERIAL_ECHOLNPGM("ok", packet.header.sync); // transmit valid packet received
          dispatch();
          stream_state = StreamState::PACKET_RESET;
          break;
        case StreamState::PACKET_RESEND:
          if (packet_retries < MAX_RETRIES || MAX_RETRIES == 0) {
            packet_retries++;
            stream_state = StreamState::PACKET_RESET;
            SERIAL_ECHO_MSG("Resend request ", packet_retries);
            SERIAL_ECHOLNPGM("rs", sync);
          }
          else
            stream_state = StreamState::PACKET_ERROR;
          break;
        case StreamState::PACKET_TIMEOUT:
          SERIAL_ECHO_MSG("Datastream timeout");
          stream_state = StreamState::PACKET_RESEND;
          break;
        case StreamState::PACKET_ERROR:
          SERIAL_ECHOLNPGM("fe", packet.header.sync);
          reset(); // reset everything, resync required
          stream_state = StreamState::PACKET_RESET;
          break;
      }
    }

    #pragma GCC diagnostic pop
  }

  void dispatch() {
    switch (static_cast<Protocol>(packet.header.protocol())) {
      case Protocol::CONTROL:
        switch (static_cast<ProtocolControl>(packet.header.type())) {
          case ProtocolControl::CLOSE: // revert back to ASCII mode
            card.flag.binary_mode = running = false;
            break;
          default:
            SERIAL_ECHO_MSG("Unknown BinaryProtocolControl Packet");
        }
        break;
      case Protocol::FILE_TRANSFER:
        SDFileTransferProtocol::process(packet.header.type(), packet.buffer, packet.header.size); // send user data to be processed
      break;
      default:
        SERIAL_ECHO_MSG("Unsupported Binary Protocol");
    }
  }

  void idle() {
    // Some Protocols may need periodic updates without new data
    SDFileTransferProtocol::idle();
    // Only the host ends binary mode. A host that is gone (it gave up while M28 B1 waited behind a long
    // command, or it lost the link) would leave Marlin deaf to G-code: go back to G-code after TIMEOUT ms
    // without a byte.
    if (silence.elapsed()) {
      SDFileTransferProtocol::end();
      card.flag.binary_mode = running = false;
      SERIAL_ECHO_MSG("Binary transfer: no data for ", SDFileTransferProtocol::TIMEOUT / 1000, " s, back to G-code");
    }
  }

  bool running = false;  // in binary mode since the last receive()
  TDelay<SDFileTransferProtocol::TIMEOUT> silence;

  uint8_t  packet_retries, sync;
  uint16_t buffer_next_index;
  uint32_t bytes_received;
  StreamState stream_state = StreamState::PACKET_RESET;
};

extern BinaryStream binaryStream[NUM_SERIAL];
