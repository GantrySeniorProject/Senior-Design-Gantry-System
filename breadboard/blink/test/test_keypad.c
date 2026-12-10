/*
  test_keypad.c - PC test for main/keypad.h (no ESP-IDF needed).
  Build and run from breadboard/blink:
    gcc -Wall -Wextra -Werror -std=c11 -I main test/test_keypad.c -o test_keypad && ./test_keypad

  Models the keypad as a switch network: each held key joins its row and
  column. Only two pins are wired: R4 (pin 5) to GND and C1 (pin 4) to the
  ESP32 input with a pull-up. keypad_estop() runs against this model for every
  one of the 2^16 key combinations: * always E-stops, and no one or two other
  keys can. Three or more keys can make a sneak path from C1 to GND without *
  (e.g. 0 + 2 + 1); that reads as an E-stop, which errs on the safe side.
*/
#include <stdio.h>
#include <stdint.h>
#include "keypad.h"

enum { PIN_C1 = 4 };
static const char LAYOUT[4][5] = {"123A", "456B", "789C", "*0#D"};

static uint32_t pressed;          // bit r*4+c = key at row r, column c held
static int reads;
static int failures;

#define CHECK(cond, ...) do { if (!(cond)) { failures++; if (failures <= 20) { \
  printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

// Nets 0..3 = R1..R4, 4..7 = C1..C4. Only R4 is tied to GND.
static int parent[8];
static int find(int x) { while (parent[x] != x) x = parent[x]; return x; }

static int net_is_low(int net) {
  for (int i = 0; i < 8; i++) parent[i] = i;
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (pressed >> (r * 4 + c) & 1) parent[find(r)] = find(4 + c);
  return find(net) == find(3);
}

static int fake_get(int pin) {
  reads++;
  CHECK(pin == PIN_C1, "read of unexpected pin %d", pin);
  return !net_is_low(4);          // pull-up: high unless joined to GND
}

static const keypad_io_t io = { .get = fake_get, .pinC1 = PIN_C1 };

static int key_bit(char k) {
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (LAYOUT[r][c] == k) return r * 4 + c;
  return -1;
}
static int popcount16(uint32_t v) { int n = 0; while (v) { n += v & 1; v >>= 1; } return n; }
static uint32_t keys(const char *s) { uint32_t m = 0; for (; *s; s++) m |= 1u << key_bit(*s); return m; }

int main(void) {
  const uint32_t STAR = keys("*");

  // Every key combination: * always E-stops; without *, only a sneak path
  // through 3+ keys can (the reading always matches the switch network)
  int sneaks = 0;
  for (uint32_t k = 0; k < 65536; k++) {
    pressed = k;
    reads = 0;
    bool e = keypad_estop(&io);
    CHECK(e == (net_is_low(4) != 0), "keys 0x%04x: estop %d doesn't match the network", (unsigned)k, e);
    CHECK(reads == 1, "keys 0x%04x: %d reads (want 1)", (unsigned)k, reads);
    if (k & STAR) CHECK(e, "keys 0x%04x: * held but no E-stop", (unsigned)k);
    else if (e) {
      sneaks++;
      CHECK(popcount16(k) >= 3, "keys 0x%04x: E-stop without * from %d keys", (unsigned)k, popcount16(k));
    }
  }
  printf("%d combinations without * read as E-stop (sneak paths, 3+ keys)\n", sneaks);

  // Each key on its own: only * does anything
  const char *all = "123A456B789C*0#D";
  for (const char *p = all; *p; p++) {
    pressed = keys((char[]){ *p, 0 });
    CHECK(keypad_estop(&io) == (*p == '*'), "key %c alone", *p);
  }

  // Named cases
  pressed = 0;              CHECK(!keypad_estop(&io), "nothing pressed");
  pressed = keys("*");      CHECK(keypad_estop(&io), "* = E-stop");
  pressed = keys("0#D");    CHECK(!keypad_estop(&io), "rest of row 4 (old limit keys) does nothing");
  pressed = keys("147");    CHECK(!keypad_estop(&io), "rest of column 1 does nothing");
  pressed = keys("1A");     CHECK(!keypad_estop(&io), "old MAX keys do nothing");
  pressed = keys("01");     CHECK(!keypad_estop(&io), "0 + 1: no path from C1 to GND");
  pressed = keys("012");    CHECK(keypad_estop(&io), "0 + 2 + 1: sneak path C1-R1-C2-R4 reads as E-stop (safe side)");
  pressed = keys("*0123456789ABCD#"); CHECK(keypad_estop(&io), "every key held still E-stops");

  printf("%s (%d failures)\n", failures ? "FAILED" : "ALL TESTS PASSED", failures);
  return failures ? 1 : 0;
}
