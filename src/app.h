#ifndef APP_H
#define APP_H

#include <stddef.h>

// maximum number of pins we support
// no point in having more since only GPIO 0..31 are accessible on the header
#define PINS_MAX 32

enum trig_type_e {
  TRIG_TYPE_RISING = 0,
  TRIG_TYPE_FALLING,
  TRIG_TYPE_ANY,
  TRIG_TYPE_IMMEDIATE,
};

// SPI decode configuration for the scope UI; pins are -1 when not configured
struct spi_conf_t {
  int sck;
  int mosi;
  int miso;
  int cs;
  int mode; // SPI mode 0..3 (CPOL/CPHA)
  int lsb;  // non-zero: LSB first
};

// app configuration structure
struct conf_t {
  int capture_len;            // capture window length, milliseconds
  size_t num_samples;         // number of samples per capture
  unsigned int sample_rate;   // requested sample rate, Hz
  enum trig_type_e trig;
  int pins[PINS_MAX];
  unsigned int num_pins;
  char names[PINS_MAX][24];   // optional probe labels, empty if not given
  struct spi_conf_t spi;
};

extern struct conf_t conf;

// save the current DMA buffer as a sigrok PulseView capture file;
// the generated file name is written into filename
int save_sr(size_t num_samples, char *filename, double samp_rate);

// read the current logic level of a BCM GPIO pin
int get_gpio(int pin);

#endif