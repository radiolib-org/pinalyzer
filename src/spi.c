#include "spi.h"

// decode the SPI stream in samples[start .. start + count) into out.
// Bits are collected on the sampling edge: the leading edge when CPHA=0,
// the trailing edge otherwise. With a chip select configured, bytes are only
// collected while CS is low and partial bytes at transaction ends are dropped.
void spi_decode(const uint32_t *samples, size_t start, size_t count, const struct spi_conf_t *spi, struct spi_decode_t *out) {
  out->len = 0;
  out->txn_cnt = 0;
  if((count < 2) || (spi->sck < 0) || (spi->mosi < 0)) {
    return;
  }

  const uint32_t sck_bit = 1UL << (spi->sck & 31);
  const uint32_t mosi_bit = 1UL << (spi->mosi & 31);
  const uint32_t miso_bit = (spi->miso >= 0) ? (1UL << (spi->miso & 31)) : 0;
  const uint32_t cs_bit = (spi->cs >= 0) ? (1UL << (spi->cs & 31)) : 0;

  const int cpol = (spi->mode & 2) != 0;
  const int cpha = (spi->mode & 1) != 0;

  // without chip select the whole window is one transaction
  out->txn[0] = 0;
  out->txn_cnt = 1;

  int bits = 0;
  uint8_t tx_byte = 0;
  uint8_t rx_byte = 0;
  int cs_active = (spi->cs < 0) || !(samples[start] & cs_bit);

  for(size_t i = start + 1; i < start + count; i++) {
    const uint32_t prev = samples[i - 1];
    const uint32_t cur = samples[i];

    if(spi->cs >= 0) {
      const int asserted = !(cur & cs_bit);
      if(cs_active && !asserted) {
        cs_active = 0;
        bits = 0; // incomplete byte at the end of a transaction is dropped
        tx_byte = 0;
        rx_byte = 0;
      } else if(!cs_active && asserted) {
        cs_active = 1;
        if((out->txn_cnt < SPI_MAX_TXN) && (out->len < SPI_MAX_BYTES)) {
          out->txn[out->txn_cnt++] = (uint16_t)out->len;
        }
      }
    }
    if(!cs_active) {
      continue;
    }

    const int rising = !(prev & sck_bit) && (cur & sck_bit);
    const int falling = (prev & sck_bit) && !(cur & sck_bit);
    const int leading = cpol ? falling : rising;
    const int trailing = cpol ? rising : falling;
    if(!(cpha ? trailing : leading)) {
      continue;
    }

    const int shift = spi->lsb ? bits : 7 - bits;
    tx_byte |= (uint8_t)(((cur & mosi_bit) != 0) << shift);
    rx_byte |= (uint8_t)(((cur & miso_bit) != 0) << shift);
    if(++bits == 8) {
      bits = 0;
      if(out->len < SPI_MAX_BYTES) {
        out->tx[out->len] = tx_byte;
        out->rx[out->len] = rx_byte;
        out->len++;
      }
      tx_byte = 0;
      rx_byte = 0;
    }
  }
}