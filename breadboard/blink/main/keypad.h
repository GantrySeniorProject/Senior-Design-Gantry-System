/*
  keypad.h - E-stop from the kit's 4x4 membrane keypad. Only the * key is used.
  Hardware-independent: the GPIO read is passed in, so the same code runs on
  the ESP32 and in the PC test (test/test_keypad.c).

  Wiring (see breadboard/pinplan.txt), keypad pins numbered as printed:
            C1   C2   C3   C4
      R1     1    2    3    A
      R2     4    5    6    B
      R3     7    8    9    C
      R4     *    0    #    D      pin 5 (R4) -> GND
    pin 4 (C1) -> pinC1 (input with pull-up). No other keypad pins are wired.

    * joins C1 to R4 (GND), so C1 reads low = E-stop. 1 / 4 / 7 join C1 to
    unwired rows and 0 / # / D join GND to unwired columns: every other key
    does nothing. The limits come from the simulated presses (px0 / px1 /
    py0 / py1, the web page's MIN / MAX buttons).
*/
#pragma once
#include <stdbool.h>

typedef struct {
  int (*get)(int pin);                 // 0 = low
  int pinC1;
} keypad_io_t;

static inline bool keypad_estop(const keypad_io_t *io) {
  return io->get(io->pinC1) == 0;
}
