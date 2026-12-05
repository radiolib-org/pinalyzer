// Interactive oscilloscope-style UI for pinalyzer, built on ncurses.
//
// The scope repeatedly arms the one-shot DMA capture: it waits for the
// configured trigger edge (with an auto-trigger timeout, so the display never
// freezes on a silent pin), captures a frame and renders the samples as
// per-channel waveform rows. Rendering decimates the sample buffer: every
// terminal cell covers a fixed number of samples (the timebase) and shows the
// high rail, the low rail, or a transition marker depending on the levels
// seen within the cell.

#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <langinfo.h>
#include <locale.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#include <ncursesw/ncurses.h>

#include "app.h"
#include "dma/dma.h"
#include "scope.h"

// geometry
#define LABEL_WIDTH 12 // characters reserved for the channel labels
#define MIN_COLS 40
#define MIN_ROWS 6

// auto-trigger timeout: if no trigger edge is seen within this time, the frame
// is captured anyway (free-running display)
#define AUTO_TRIG_MS 250

// timebase steps: number of samples represented by a single terminal cell
static const size_t timebase_steps[] = { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000 };
#define TIMEBASE_STEPS (sizeof(timebase_steps) / sizeof(timebase_steps[0]))

// waveform glyphs, UTF-8 with an ASCII fallback for terminals without UTF-8
static const char *glyph_high = "\xe2\x96\x94"; // ▔ upper one block
static const char *glyph_low = "\xe2\x96\x81";  // ▁ lower one block
static const char *glyph_trn = "\xe2\x95\xaa";  // ╪ box drawings

// runtime state
static bool ui_active = false;
static volatile sig_atomic_t quit_requested = false;
static volatile sig_atomic_t winch_requested = false;

static enum { STATE_RUN, STATE_ARMED, STATE_PAUSED } state = STATE_RUN;
static size_t tb_idx = TIMEBASE_STEPS - 1; // samples-per-cell index, tuned at startup
static unsigned long frame_count = 0;
static bool help_open = false;
static bool pending_save = false;
static char status_msg[64] = "";
static long long msg_until_ms = 0;

static void sigwinch_handler(int sig) {
  (void)sig;
  winch_requested = 1;
}

// make sure the terminal is restored on every exit path (signals, errors)
static void scope_atexit(void) {
  if(ui_active) {
    endwin();
    ui_active = false;
  }
}

static long long now_ms(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void set_msg(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(status_msg, sizeof(status_msg), fmt, ap);
  va_end(ap);
  msg_until_ms = now_ms() + 4000;
}

static const char *trig_name(void) {
  switch(conf.trig) {
    case TRIG_TYPE_RISING:
      return "rising";
    case TRIG_TYPE_FALLING:
      return "falling";
    case TRIG_TYPE_ANY:
      return "any";
    default:
      return "immediate";
  }
}

// format a sample count for the status line (1234, 12.3k, 1.23M)
static void fmt_samples(char *buf, size_t buflen, size_t val) {
  if(val < 1000) {
    snprintf(buf, buflen, "%zu", val);
  } else if(val < 1000000) {
    snprintf(buf, buflen, "%.1fk", val / 1000.0);
  } else {
    snprintf(buf, buflen, "%.2fM", val / 1000000.0);
  }
}

// number of waveform cells that fit on screen for the current timebase
static size_t win_samples(void) {
  int wave_cols = COLS - LABEL_WIDTH;
  if(wave_cols < 1) {
    return 0;
  }
  size_t win = (size_t)wave_cols * timebase_steps[tb_idx];
  if(win > conf.num_samples) {
    win = conf.num_samples;
  }
  return win;
}

static void handle_input(void) {
  if(help_open) {
    // any key closes the help overlay
    if(getch() != ERR) {
      help_open = false;
    }
    return;
  }

  int ch;
  while((ch = getch()) != ERR) {
    switch(ch) {
      case 'q':
      case 'Q':
      case 27: // Esc
        quit_requested = true;
        break;
      case ' ':
        if(state == STATE_PAUSED) {
          state = STATE_RUN;
        } else {
          // abort any running transfer so the display freezes immediately
          dma_stop();
          state = STATE_PAUSED;
        }
        break;
      case 't':
        conf.trig = (enum trig_type_e)(((int)conf.trig + 1) % (TRIG_TYPE_IMMEDIATE + 1));
        set_msg("trigger: %s", trig_name());
        break;
      case '+':
      case '=':
        // zoom in: fewer samples per cell
        if(tb_idx > 0) {
          tb_idx--;
        }
        break;
      case '-':
      case '_':
        // zoom out: more samples per cell
        if(tb_idx + 1 < TIMEBASE_STEPS) {
          tb_idx++;
        }
        break;
      case 's':
      case 'S':
        pending_save = true;
        break;
      case 'h':
      case 'H':
      case '?':
        help_open = true;
        break;
      default:
        break; // ignore keys we don't use (arrows, function keys, ...)
    }
  }
}

// wait for the configured trigger edge on the first pin; returns true if the
// trigger fired, false on the auto-trigger timeout. Keys are pumped while
// waiting so quit and pause stay responsive.
static bool wait_for_trigger(void) {
  int prev = get_gpio(conf.pins[0]);
  for(int elapsed = 0; elapsed < AUTO_TRIG_MS; elapsed++) {
    handle_input();
    if(quit_requested || (state == STATE_PAUSED)) {
      return false;
    }

    int curr = get_gpio(conf.pins[0]);
    bool fired = false;
    switch(conf.trig) {
      case TRIG_TYPE_ANY:
        fired = (curr != prev);
        break;
      case TRIG_TYPE_RISING:
        fired = ((!prev) && curr);
        break;
      case TRIG_TYPE_FALLING:
        fired = (prev && (!curr));
        break;
      default:
        break;
    }
    prev = curr;
    if(fired) {
      return true;
    }
    napms(1);
  }
  return false;
}

// wait for the DMA frame to complete, pumping keys; returns false if the wait
// was interrupted by quit or pause (the incomplete frame is then discarded)
static bool wait_for_frame(void) {
  int total_ms = conf.capture_len + 1;
  for(int elapsed = 0; elapsed < total_ms; elapsed += 5) {
    napms(5);
    handle_input();
    if(quit_requested) {
      return false;
    }
    if(state == STATE_PAUSED) {
      dma_stop();
      return false;
    }
  }
  return true;
}

static void do_save(void) {
  char filename[64];
  double samp_rate = ((double)conf.num_samples / conf.capture_len) / 1000.0;
  if(save_sr(conf.num_samples, filename, samp_rate) == EXIT_SUCCESS) {
    set_msg("saved %s", filename);
  } else {
    set_msg("save failed");
  }
}

static void draw_status(void) {
  int maxw = COLS - 1;
  if(maxw < 10) {
    return;
  }

  char tb[16];
  char win[16];
  fmt_samples(tb, sizeof(tb), timebase_steps[tb_idx]);
  size_t win_s = win_samples();
  fmt_samples(win, sizeof(win), win_s);

  double rate_hz = ((double)conf.num_samples * 1000.0) / conf.capture_len;
  double win_ms = (rate_hz > 0) ? ((double)win_s / rate_hz) * 1000.0 : 0;

  const char *state_str = "RUN";
  if(state == STATE_PAUSED) {
    state_str = "PAUSED";
  } else if(state == STATE_ARMED) {
    state_str = "ARMED";
  }

  char line[192];
  // note: the transient message goes right after the state, so it stays
  // visible even on narrow (80 column) terminals
  int n = snprintf(line, sizeof(line), " %s", state_str);
  if((n > 0) && ((size_t)n < sizeof(line)) && status_msg[0] && (now_ms() < msg_until_ms)) {
    n += snprintf(line + n, sizeof(line) - n, " | %s", status_msg);
  }
  if((n > 0) && ((size_t)n < sizeof(line))) {
    n += snprintf(line + n, sizeof(line) - n, " | %.3f MSps | trig %s (p%d) | %sS/cell | win %sS / %.0f ms | #%lu",
                  rate_hz / 1000000.0, trig_name(), conf.pins[0], tb, win, win_ms, frame_count);
  }
  if(n <= 0) {
    return;
  }

  // note channels that do not fit on screen
  int overflow = (int)conf.num_pins - (LINES - 2);
  if((overflow > 0) && ((size_t)n < sizeof(line))) {
    snprintf(line + n, sizeof(line) - n, " | +%d ch", overflow);
  }

  attron(A_REVERSE);
  mvaddnstr(0, 0, line, maxw);
  clrtoeol();
  attroff(A_REVERSE);
}

static void draw_footer(void) {
  if(COLS < 10) {
    return;
  }
  attron(A_REVERSE);
  mvaddnstr(LINES - 1, 0, " q:quit  space:run/pause  t:trigger  +/-:zoom  s:save  h:help ", COLS - 1);
  clrtoeol();
  attroff(A_REVERSE);
}

static void draw_waveforms(void) {
  int wave_cols = COLS - LABEL_WIDTH;
  if(wave_cols < 8) {
    return;
  }

  size_t tb = timebase_steps[tb_idx];
  size_t shown = win_samples() / tb;

  const uint32_t *samples = (const uint32_t *)dma_get_samp_ptr(0);

  int chans = (int)conf.num_pins;
  int max_chans = LINES - 2; // status line + footer
  if(chans > max_chans) {
    chans = max_chans;
  }

  for(int c = 0; c < chans; c++) {
    uint32_t bit = 1UL << (conf.pins[c] & 31);

    // channel label: probe name if provided, else the BCM pin number
    char label[32];
    if(conf.names[c][0] != '\0') {
      snprintf(label, sizeof(label), "%s", conf.names[c]);
    } else {
      snprintf(label, sizeof(label), "p%d", conf.pins[c]);
    }
    mvaddnstr(c + 1, 0, label, LABEL_WIDTH - 2);

    for(size_t cell = 0; cell < shown; cell++) {
      const uint32_t *p = samples + cell * tb;
      bool hi = false;
      bool lo = false;
      for(size_t k = 0; k < tb; k++) {
        if(p[k] & bit) {
          hi = true;
        } else {
          lo = true;
        }
        if(hi && lo) {
          break;
        }
      }
      mvaddstr(c + 1, LABEL_WIDTH + (int)cell, hi ? (lo ? glyph_trn : glyph_high) : glyph_low);
    }
  }
}

static void draw_help(void) {
  char trig_line[80];
  snprintf(trig_line, sizeof(trig_line),
           "The trigger is polled on the first pin (p%d). If no edge is seen", conf.pins[0]);

  static const char *lines[] = {
    "pinalyzer scope",
    "",
    "q, Esc     quit",
    "space      pause / resume capture",
    "t          cycle trigger: rising, falling, any, immediate",
    "+ , -      zoom: samples per terminal cell",
    "s          save the current frame to out/pinalyzer_*.sr",
    "h, ?       toggle this help",
    "",
  };
  const char *after[] = { trig_line, "within 250 ms, the frame is captured anyway (auto-trigger).", "", "press any key to close" };

  int nlines = (int)(sizeof(lines) / sizeof(lines[0]) + sizeof(after) / sizeof(after[0]));
  int width = 0;
  for(int i = 0; i < (int)(sizeof(lines) / sizeof(lines[0])); i++) {
    int len = (int)strlen(lines[i]);
    if(len > width) {
      width = len;
    }
  }
  for(int i = 0; i < (int)(sizeof(after) / sizeof(after[0])); i++) {
    int len = (int)strlen(after[i]);
    if(len > width) {
      width = len;
    }
  }
  width += 6;
  int height = nlines + 2;
  if(width > COLS - 2) {
    width = COLS - 2;
  }
  if(height > LINES - 2) {
    height = LINES - 2;
  }

  int top = (LINES - height) / 2;
  int left = (COLS - width) / 2;
  WINDOW *win = newwin(height, width, top, left);
  if(!win) {
    return;
  }

  box(win, 0, 0);
  int row = 1;
  for(int i = 0; i < (int)(sizeof(lines) / sizeof(lines[0])); i++) {
    mvwaddnstr(win, row++, 2, lines[i], width - 4);
  }
  for(int i = 0; i < (int)(sizeof(after) / sizeof(after[0])); i++) {
    mvwaddnstr(win, row++, 2, after[i], width - 4);
  }
  wrefresh(win);
  napms(50);
  delwin(win);
}

int scope_run(void) {
  // UTF-8 locale for the waveform glyphs
  setlocale(LC_ALL, "");

  if(!isatty(STDIN_FILENO) || !isatty(STDOUT_FILENO)) {
    fprintf(stderr, "Scope mode requires a terminal.\n");
    return(EXIT_FAILURE);
  }

  // sanity: the capture length is used as a divisor for the sample rate
  if(conf.capture_len < 1) {
    conf.capture_len = 1;
  }

  initscr();
  ui_active = true;
  atexit(scope_atexit);
  cbreak();
  noecho();
  nodelay(stdscr, TRUE);
  keypad(stdscr, TRUE);
  curs_set(0);

  // handle terminal resizes ourselves (deterministic stdscr resizing)
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = sigwinch_handler;
  sigaction(SIGWINCH, &sa, NULL);

  // ASCII fallback for terminals without a UTF-8 codeset
  const char *codeset = nl_langinfo(CODESET);
  if((codeset == NULL) || (strcasecmp(codeset, "UTF-8") != 0 && strcasecmp(codeset, "UTF8") != 0)) {
    glyph_high = "-";
    glyph_low = "_";
    glyph_trn = "x";
  }

  // default timebase: fit the whole capture buffer across the screen
  int wave_cols = COLS - LABEL_WIDTH;
  if(wave_cols > 0) {
    size_t want = conf.num_samples / (size_t)wave_cols;
    tb_idx = TIMEBASE_STEPS - 1;
    for(size_t i = 0; i < TIMEBASE_STEPS; i++) {
      if(timebase_steps[i] >= want) {
        tb_idx = i;
        break;
      }
    }
  }

  // draw the initial (empty) screen before the first frame arrives
  erase();
  draw_status();
  draw_waveforms();
  draw_footer();
  refresh();

  while(!quit_requested) {
    handle_input();
    if(quit_requested) {
      break;
    }

    if(winch_requested) {
      winch_requested = 0;
      struct winsize ws;
      if(ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && (ws.ws_row > 0) && (ws.ws_col > 0)) {
        resizeterm(ws.ws_row, ws.ws_col);
      }
      clearok(stdscr, TRUE);
    }

    if(help_open) {
      draw_help();
      refresh();
      continue;
    }

    if(pending_save) {
      pending_save = false;
      do_save();
    }

    if((COLS < MIN_COLS) || (LINES < MIN_ROWS)) {
      attron(A_REVERSE);
      mvaddnstr(0, 0, " terminal too small - enlarge it (q quits) ", COLS - 1);
      clrtoeol();
      attroff(A_REVERSE);
      refresh();
      napms(100);
      continue;
    }

    if(state == STATE_PAUSED) {
      draw_status();
      refresh();
      napms(100);
      continue;
    }

    // trigger phase (skipped for immediate triggering)
    if(conf.trig != TRIG_TYPE_IMMEDIATE) {
      state = STATE_ARMED;
      draw_status();
      refresh();
      (void)wait_for_trigger();
      if(quit_requested) {
        break;
      }
      if(state == STATE_PAUSED) {
        continue; // paused while armed, nothing was captured
      }
    }
    state = STATE_RUN;

    // capture a single frame
    dma_start();
    if(!wait_for_frame()) {
      // interrupted by quit or pause, the frame is discarded
      if(state != STATE_PAUSED) {
        state = STATE_RUN;
      }
      continue;
    }
    frame_count++;

    // render the frame
    erase();
    draw_status();
    draw_waveforms();
    draw_footer();
    refresh();
  }

  endwin();
  ui_active = false;
  return(EXIT_SUCCESS);
}