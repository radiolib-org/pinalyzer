#ifndef SPI_H
#define SPI_H

#include <stddef.h>
#include <stdint.h>

#include "app.h"

// decoded bytes kept per window; the scope display only shows a fraction of it
#define SPI_MAX_BYTES 32768
// chip-select framed transactions kept per window
#define SPI_MAX_TXN 512

struct spi_decode_t {
  uint8_t tx[SPI_MAX_BYTES];  // bytes received on MOSI
  uint8_t rx[SPI_MAX_BYTES];  // bytes received on MISO, only when configured
  size_t len;                 // valid byte count in tx/rx
  uint16_t txn[SPI_MAX_TXN];  // byte index where each transaction starts
  uint16_t txn_cnt;
};

// decode the SPI stream in samples[start .. start + count) into out;
// out is always initialized, len/txn_cnt are 0 when no byte completes
void spi_decode(const uint32_t *samples, size_t start, size_t count, const struct spi_conf_t *spi, struct spi_decode_t *out);

#endif