#ifndef SCOPE_H
#define SCOPE_H

// run the interactive oscilloscope-style terminal UI (ncurses);
// repeatedly captures triggered frames and renders them as waveforms.
// returns the process exit code
int scope_run(void);

#endif