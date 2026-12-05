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
#include "../platforms.h"

#ifdef HAL_STM32

#include "../../inc/MarlinConfig.h"

#if ENABLED(BINARY_FILE_TRANSFER_SPI)

#include "SpiRxDma.h"

SpiRxDma spi_rx;
__attribute__((aligned(32))) uint8_t SpiRxDma::buf[SpiRxDma::SIZE];
uint32_t SpiRxDma::head = 0, SpiRxDma::tail = 0;

uint32_t SpiRxDma::dmaHead() {
  if (SPI2->SR & SPI_SR_OVR) SPI2->IFCR = SPI_IFCR_OVRC;  // a byte was lost: the packet checksum asks for a resend
  return (SIZE - DMA1_Stream7->NDTR) & (SIZE - 1);
}

void SpiRxDma::begin() {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_SPI2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  GPIO_InitTypeDef gpio = {};
  gpio.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;  // NSS, SCK, MOSI. MISO (PB14) stays an input: only the host talks.
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(GPIOB, &gpio);

  SPI2->CR1 = 0;
  SPI2->IFCR = 0xFFFFFFFF;
  SPI2->CFG1 = (7U << SPI_CFG1_DSIZE_Pos) | SPI_CFG1_RXDMAEN;  // 8-bit frames, a DMA request per byte
  SPI2->CFG2 = (2U << SPI_CFG2_COMM_Pos);                       // slave, simplex receiver, mode 0, NSS by the pin

  DMA1_Stream7->CR = 0;
  while (DMA1_Stream7->CR & DMA_SxCR_EN) { }
  DMA1->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
  DMA1_Stream7->PAR = (uint32_t)&SPI2->RXDR;
  DMA1_Stream7->M0AR = (uint32_t)buf;
  DMA1_Stream7->NDTR = SIZE;
  DMA1_Stream7->FCR = 0;                                         // direct mode
  DMAMUX1_Channel7->CCR = DMA_REQUEST_SPI2_RX;                   // DMA1 streams 0-7 are DMAMUX1 channels 0-7
  DMA1_Stream7->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1 | DMA_SxCR_EN;
  SPI2->CR1 = SPI_CR1_SPE;
  head = tail = 0;

  OUT_WRITE(BINARY_FILE_TRANSFER_SPI_READY_PIN, HIGH);          // tells the host it may send by SPI
}

#endif // BINARY_FILE_TRANSFER_SPI
#endif // HAL_STM32
