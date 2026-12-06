# pinalyzer
[![build](https://github.com/radiolib-org/pinalyzer/actions/workflows/build.yml/badge.svg)](https://github.com/radiolib-org/pinalyzer/actions/workflows/build.yml)

Raspberry Pi-based logic analyzer. Supports capturing up to 32 GPIO pins and triggering on rising/falling/any edge. Compatible with sigrok file format.

## Dependencies

* cmake >= 3.18
* libzip (can be installed by `sudo apt install libzip-dev`)
* ncurses with wide character support (can be installed by `sudo apt install libncurses-dev`)

## Building

Simply call the `build.sh` script.

## Usage

Start the program by calling `sudo ./build/pinalyzer`. Check the helptext `./build/pinalyzer --help` for all options. At least one pin is required to perform the capture. After starting, the program will wait for the specified trigger on the first pin defined by the `-p` argument, and then capture the state of the specified pins. Multiple pins may be specified, the pin number is the BCM pin number.

Output is a `.sr` file compatible with [sigrok PulseView](https://sigrok.org/wiki/PulseView).

An example call to capture SPI traffic on the [RadioHAT](https://github.com/radiolib-org/RadioHAT) to trigger on falling edge of NSS0 and capture 100 milliseconds of data sampled without rate limiting, with pins labeled with SPI signal names (using sigrok PulseView SPI names):

```
sudo ./build/pinalyzer -tf -l100 -p4 -p17 -p27 -p22 -nCS#0 -nCLK -nMISO -nMOSI
```

### Scope mode

The `-S` / `--scope` option runs an interactive oscilloscope-style terminal UI instead of a one-shot capture. The UI repeatedly captures triggered frames and renders them as live waveforms, one row per pin:

```
sudo ./build/pinalyzer -S -p4 -p17 -p27 -p22 -nCS#0 -nCLK -nMISO -nMOSI
```

Keys:

| Key | Action |
| --- | --- |
| `q`, `Esc` | quit |
| `space` | cycle modes: run → single-trigger → stopped → run |
| `t` | cycle trigger type (rising, falling, any, immediate) |
| `+`, `-` | zoom (samples per terminal cell) |
| `←` / `→`, `PgUp` / `PgDn` | pan the view window (one cell / one page) |
| `s` | save the current frame to `out/pinalyzer_*.sr` |
| `h`, `?` | help |

When zoomed in, the view window can be panned through the captured frame with the arrow keys and Page Up/Down. The status line shows the window start position as a time offset from the trigger, e.g. `@ 12.5ms` (adaptive units: ns/us/ms/s).

### SPI decoding

The `--spi-*` options decode the SPI bus from the captured samples and show the bytes as extra rows below the traces, following zoom and pan:

```
sudo ./build/pinalyzer -S -t f -s 1000000 -l 200 -p11 -p10 -p9 -nSCK -nMOSI -nMISO --spi-sck 11 --spi-mosi 10 --spi-miso 9
```

| Option | Meaning |
| --- | --- |
| `--spi-sck`, `--spi-mosi` | BCM pins for SCK and MOSI (both required to enable decoding) |
| `--spi-miso` | optional MISO pin; adds a second row with the received bytes |
| `--spi-cs` | optional active-low chip select; frames the decode into transactions separated by `&#124;` |
| `--spi-mode` | SPI mode (CPOL/CPHA), defaults to `0` |
| `--spi-lsb` | decode bits LSB first (default is MSB first) |

All configured SPI pins must be part of the capture set given with `-p`. The MOSI row shows the bytes shifted out by the host, e.g. `m0 5D 00 12 | 5D 00 34`; `(idle)` or `(cs idle)` is shown while no byte completes in the visible window. Decoding runs in the scope UI only.

The `space` key cycles through three modes: **run** captures frames continuously; **single-trigger** waits for the next trigger edge (without the auto-trigger timeout), captures exactly one frame starting at that edge, then stops; **stopped** freezes the display, and pressing `space` again resumes continuous capture.

The trigger is polled on the first pin. If no trigger edge is seen within 250 ms, the frame is captured anyway (auto-trigger), so the display keeps updating even without a signal. Note that the captured pins should be configured as inputs, since the UI only reads their state.

## Limitations

Because the program uses memory-mappign via `/dev/mem`, it has to be run as root!

Since this program runs on Linux (a non-realtime OS), the sampling rate is somewhat limited. Sampling of pins is performed by DMA, which in testing on Raspberry Pi 4 can get up to 4 - 5 MHz, which is enough to reliably decode a 1 MHz SPI bus. For sampling rates 1 MHz and more, no throttling is performed. Below this threshold, the sample rate is controlled by a timer.

Since writing samples to file directly would be very slow, the program allocates a working buffer, size of which depends on the capture length and sampling rate. Higher sampling rates with longer captures require larger buffers. As a rule of thumb, the buffer size should not exceed 500k samples (so for example, at 5 Msps, the maximum capture length is about 100 milliseconds).
