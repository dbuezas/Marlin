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
 * BINARY_FILE_TRANSFER_SPI: an SPI slave that only receives, into a ring buffer filled by circular DMA.
 * STM32H7, SPI2 on PB12 (NSS), PB13 (SCK) and PB15 (MOSI): the ESP WiFi header of the BTT SKR 3.
 * The host (Marlink) sends binary file transfer packets this way; the answers still go out over serial.
 * There is no flow control: the host may not have more bytes in flight than the ring holds. The
 * protocol's window (a few packets before their "ok") keeps it far below that.
 */

#include <stdint.h>

class SpiRxDma {
public:
  static constexpr uint32_t SIZE = 32768;  // a power of 2
  static void begin();
  static void flush() { tail = head = dmaHead(); }
  static int available() {
    if (head == tail) head = dmaHead();  // a register read only when the bytes seen so far are used up
    return (head - tail) & (SIZE - 1);
  }
  static int read() {
    if (!available()) return -1;
    const uint8_t c = buf[tail];
    tail = (tail + 1) & (SIZE - 1);
    return c;
  }
  // The bytes that can be read in one piece, up to the end of the ring, without taking them: p points
  // at the first one. consume() takes them.
  static uint32_t contiguous(const uint8_t *&p) {
    const uint32_t n = available();
    p = &buf[tail];
    return n < SIZE - tail ? n : SIZE - tail;
  }
  static void consume(const uint32_t n) { tail = (tail + n) & (SIZE - 1); }
private:
  static uint8_t buf[SIZE];
  static uint32_t head, tail;
  static uint32_t dmaHead();
};

extern SpiRxDma spi_rx;
