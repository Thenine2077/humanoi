// guard.h — Mega-level lidar guard: the Pi (relay_bridge) reports blocked directions every 50 ms ("G <bits>")
// The Mega won't drive in those directions, whether the command comes from the RC remote or ROS
// Separate file with no Arduino API, so it can be compiled and tested on a PC (tools/mega_sim)
#pragma once
#include <stdint.h>

// Direction bits — match ros2_ws/src/humanoi_base/humanoi_base/guard.py
const uint8_t G_FWD = 1, G_BACK = 2, G_LEFT = 4, G_RIGHT = 8, G_TURN = 16, G_ALL = 31;

// Directions a set of wheel commands (FL FR RL RR: +1 forward / -1 reverse / 0 stop) moves the robot
// Same mecanum formula as relay_bridge._body_twist (forward = +x, left = +y, counter-clockwise = +)
inline uint8_t motionDirs(const int8_t w[4]) {
  int vx = w[0] + w[1] + w[2] + w[3];
  int vy = -w[0] + w[1] + w[2] - w[3];
  int wz = -w[0] + w[1] - w[2] + w[3];
  uint8_t m = 0;
  if (vx > 0) m |= G_FWD;
  if (vx < 0) m |= G_BACK;
  if (vy > 0) m |= G_LEFT;
  if (vy < 0) m |= G_RIGHT;
  if (wz != 0) m |= G_TURN;
  if (!m && (w[0] || w[1] || w[2] || w[3])) m = G_ALL;  // wheels turning but net motion is zero (wheels fighting each other) = direction unknown
  return m;
}

enum GuardState : uint8_t {
  GUARD_OFF,   // not guarding: Pi not heard since boot / Pi sent "G OFF" / operator released with SWA while LOST
  GUARD_ON,    // Pi keeps sending — block per mask
  GUARD_LOST,  // heard before, then silent past the timeout (Pi/relay_bridge down, cable unplugged) — block all directions
};

struct Guard {
  GuardState state = GUARD_OFF;
  uint8_t mask = 0;
  unsigned long last = 0;

  // n = 0..31 from "G n" · n < 0 = "G OFF" — returns true if the state or mask changed (should be reported)
  bool onMessage(int n, unsigned long now) {
    GuardState s = n < 0 ? GUARD_OFF : GUARD_ON;
    uint8_t m = n < 0 ? 0 : (uint8_t)(n & G_ALL);
    bool changed = s != state || m != mask;
    state = s;
    mask = m;
    last = now;
    return changed;
  }

  // call every loop — returns true if just lost (ON -> LOST, or OFF if lostStops = false)
  bool tick(unsigned long now, unsigned long timeout, bool lostStops) {
    if (state != GUARD_ON || now - last <= timeout) return false;
    state = lostStops ? GUARD_LOST : GUARD_OFF;
    mask = 0;
    return true;
  }

  // SWA flipped up while LOST = operator confirms driving on without lidar -> OFF (back to ON whenever the Pi resumes sending)
  bool release() {
    if (state != GUARD_LOST) return false;
    state = GUARD_OFF;
    return true;
  }

  uint8_t effective() const {
    return state == GUARD_ON ? mask : (state == GUARD_LOST ? G_ALL : 0);
  }

  // directions of a wheel-command set that are blocked (0 = clear)
  uint8_t blocks(const int8_t w[4]) const {
    return motionDirs(w) & effective();
  }
};
