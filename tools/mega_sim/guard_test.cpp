// Tests firmware/humanoi_base_mega/guard.h on a PC
//   ./guard_test            run the test suite
//   ./guard_test dirs FBSF  print the direction bits of a wheel-command set (for test_guard_e2e.py to compare with the relay_bridge formula)
#include <cstdio>
#include <cstring>

#include "../../firmware/humanoi_base_mega/guard.h"

static int fails = 0;
#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
      fails++;                                                   \
    }                                                            \
  } while (0)

static void pattern(const char *s, int8_t w[4]) {
  for (int i = 0; i < 4; i++) w[i] = s[i] == 'F' ? 1 : (s[i] == 'B' ? -1 : 0);
}

static uint8_t dirs(const char *s) {
  int8_t w[4];
  pattern(s, w);
  return motionDirs(w);
}

// RC sticks -> wheel directions, per the formula in humanoi_base_mega.ino (full-stick drive/strafe/rotate)
static uint8_t rcDirs(int drive, int strafe, int rotate) {
  int mix[4] = {drive + strafe + rotate, drive - strafe - rotate, drive - strafe + rotate, drive + strafe - rotate};
  int8_t w[4];
  for (int i = 0; i < 4; i++) w[i] = mix[i] > 0 ? 1 : (mix[i] < 0 ? -1 : 0);
  return motionDirs(w);
}

int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[1], "dirs")) {
    printf("%u\n", dirs(argv[2]));
    return 0;
  }

  // directions from wheel sets
  CHECK(dirs("SSSS") == 0);
  CHECK(dirs("FFFF") == G_FWD);
  CHECK(dirs("BBBB") == G_BACK);
  CHECK(dirs("BFFB") == G_LEFT);
  CHECK(dirs("FBBF") == G_RIGHT);
  CHECK(dirs("BFBF") == G_TURN);   // turn left
  CHECK(dirs("FBFB") == G_TURN);   // turn right
  CHECK(dirs("FSSF") == (G_FWD | G_RIGHT));  // diagonal forward-right
  CHECK(dirs("FSSS") == (G_FWD | G_RIGHT | G_TURN));  // single wheel
  CHECK(dirs("FFBB") == G_ALL);    // wheels fighting each other, net zero = unknown

  // RC sticks: CH2 up = forward, CH1 right = strafe right, CH4 = rotate
  CHECK(rcDirs(1, 0, 0) == G_FWD);
  CHECK(rcDirs(-1, 0, 0) == G_BACK);
  CHECK(rcDirs(0, 1, 0) == G_RIGHT);
  CHECK(rcDirs(0, -1, 0) == G_LEFT);
  CHECK(rcDirs(0, 0, 1) == G_TURN);
  CHECK(rcDirs(1, 1, 0) == (G_FWD | G_RIGHT));

  // all 81 sets: block all = stop every set with a turning wheel · block none = every set passes
  Guard all;
  all.onMessage(G_ALL, 0);
  Guard none;
  none.onMessage(0, 0);
  for (int n = 0; n < 81; n++) {
    int8_t w[4];
    int k = n;
    bool moving = false;
    for (int i = 0; i < 4; i++, k /= 3) {
      w[i] = (int8_t)(k % 3 - 1);
      moving |= w[i] != 0;
    }
    CHECK((all.blocks(w) != 0) == moving);
    CHECK(none.blocks(w) == 0);
  }

  // state
  Guard g;
  int8_t fwd[4], back[4];
  pattern("FFFF", fwd);
  pattern("BBBB", back);
  CHECK(g.state == GUARD_OFF && g.blocks(fwd) == 0);            // boot: Pi not heard yet = no guard
  CHECK(!g.tick(10000, 500, true));                             // OFF never times out
  CHECK(g.onMessage(G_FWD, 1000));                              // changed -> report
  CHECK(!g.onMessage(G_FWD, 1050));                             // same value -> no repeat report
  CHECK(g.blocks(fwd) == G_FWD && g.blocks(back) == 0);
  CHECK(!g.tick(1550, 500, true));                              // exactly 500 ms, not lost yet
  CHECK(g.tick(1551, 500, true) && g.state == GUARD_LOST);      // silent too long -> LOST
  CHECK(g.blocks(back) == G_BACK);                              // LOST blocks all directions
  CHECK(g.release() && g.state == GUARD_OFF);                   // SWA release
  CHECK(g.blocks(fwd) == 0);
  CHECK(!g.release());                                          // releasing again while OFF does nothing
  CHECK(g.onMessage(0, 3000) && g.state == GUARD_ON);           // Pi back -> ON
  CHECK(!g.release() && g.state == GUARD_ON);                   // ON can't be released with SWA
  CHECK(g.onMessage(-1, 3100) && g.state == GUARD_OFF);         // "G OFF"
  CHECK(!g.tick(9000, 500, true));                              // OFF doesn't turn into LOST
  g.onMessage(G_TURN, 10000);
  CHECK(g.tick(10501, 500, false) && g.state == GUARD_OFF);     // GUARD_LOST_STOPS = false -> OFF
  g.onMessage(5, 20000);
  CHECK(g.tick(20000UL + 600, 500, true));

  if (fails) {
    printf("guard_test: %d FAIL\n", fails);
    return 1;
  }
  printf("guard_test: all passed\n");
  return 0;
}
