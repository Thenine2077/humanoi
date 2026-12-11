#!/usr/bin/env python3
"""Test the greet_turn show (config/shows.yaml) in full simulation — no hardware, separate ROS_DOMAIN_ID
Mock arms (ar_dual) + program player + hand dry_run + show_mock (base/lidar/RC remote) + show (mock:=true), real shows.yaml
and the real programs.yaml plus a stand-in greet_stow_L pose (the real one is taught on the robot):
  1 SWB on the simulated remote -> one full round: turn left ~30, wave, turn right past centre to ~-30, wave, back to ~0
  2 the base only turned while the arm was at greet_stow_L (checked by the show itself, stow of this show)
  3 SWD while the base is turning -> base stops at once, second SWD ends the round
  4 a person standing next to the robot -> the turn waits (lidar guard), carries on once they step away
Run: bash tools/show_sim/run_greet_turn_test.sh   (or in the container with ROS sourced: python3 tools/show_sim/test_greet_turn.py)
"""
import math
import os
import sys
import threading
import time

import rclpy
import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import test_show as T  # noqa: E402  (start/stop/check/Client and the per-run OUT folder)

SHOWS = os.environ.get("GREET_SHOWS_FILE", "/humanoi_ws/src/humanoi_mission/config/shows.yaml")
PROGRAMS = os.environ.get("GREET_PROGRAMS_FILE", "/humanoi_ws/src/ar_program/config/programs.yaml")
STOW_STANDIN = [-0.12, -0.1396, -0.0064, -0.1261, -0.5932, 0.2517]  # = Calibrate_fin_L, only used in this test


def deg(pose):
    return math.degrees(pose[2])


def hold(sw, cl):
    """flick a switch the way an operator does: up, down for a moment, back up (the remote is read at 5 Hz)"""
    for pos, dt in (("U", 0.6), ("D", 1.2), ("U", 0.8)):
        cl.mock_cmd(f"rc {sw}={pos}")
        time.sleep(dt)


def track_yaw(cl, stop_evt, out):
    while not stop_evt.is_set():
        _, pose = cl.get()
        if pose is not None:
            out.append(deg(pose))
        time.sleep(0.05)


def main():
    data = yaml.safe_load(open(PROGRAMS))
    if "greet_wave" not in (data.get("programs") or {}):
        print(f"✗ {PROGRAMS} has no greet_wave program")
        return 1
    data["poses"]["left"].setdefault("greet_stow_L", STOW_STANDIN)
    yaml.safe_dump(data, open(f"{T.OUT}/programs.yaml", "w"), allow_unicode=True, sort_keys=False)
    open(T.ROUTES, "w").write("routes: {}\ndocks: {}\napproach: {}\n")
    print(f"Results kept in {T.OUT}", flush=True)
    rclpy.init()
    cl = T.Client()
    threading.Thread(target=rclpy.spin, args=(cl,), daemon=True).start()
    try:
        T.start("arms", ["ros2", "launch", "ar_dual", "dual_hardware.launch.py", "left_hw:=mock", "right_hw:=mock"])
        T.start("player", ["ros2", "run", "ar_program", "arm_program", "--ros-args",
                           "-p", "speed:=1.0", "-p", "max_speed:=1.0", "-p", "accel:=1.0"])
        T.start("hand", ["ros2", "run", "humanoi_games", "amazinghand_node", "--ros-args",
                         "-p", "arm:=left", "-p", "dry_run:=true"])
        T.start("mock", ["ros2", "run", "humanoi_mission", "show_mock", "--ros-args",
                         "-p", f"world_file:={T.HERE}/world_open.yaml", "-p", "lin_speed:=0.3", "-p", "ang_speed:=0.8"])
        time.sleep(8)
        T.start("show", ["ros2", "run", "humanoi_mission", "show", "run", "greet_turn", "--ros-args",
                         "-p", f"shows_file:={SHOWS}", "-p", f"routes_file:={T.ROUTES}", "-p", "mock:=true"])
        cl.wait(lambda s, p: s.get("phase") == "idle", 60, "show ready")
        time.sleep(1.0)

        print("1) SWB on the remote -> one full round", flush=True)
        yaws, done = [], threading.Event()
        threading.Thread(target=track_yaw, args=(cl, done, yaws), daemon=True).start()
        cl.flick("B")
        last, pose = cl.round_end(1, timeout=300)
        done.set()
        T.check("round 1 finished", last == "done", last)
        T.check("turned left to ~+30°", yaws and 24 <= max(yaws) <= 36, f"max {max(yaws or [0]):+.1f}°")
        T.check("turned right past centre to ~-30°", yaws and -36 <= min(yaws) <= -24, f"min {min(yaws or [0]):+.1f}°")
        T.check("back facing front (±4°)", abs(deg(pose)) < 4.0, f"{deg(pose):+.1f}°")
        T.check("base didn't wander off (< 5 cm)", math.hypot(pose[0], pose[1]) < 0.05,
                f"{pose[0]:+.3f}, {pose[1]:+.3f}")
        log = open(f"{T.OUT}/show.log", encoding="utf-8", errors="replace").read()
        T.check("greet_wave played twice", log.count("greet_wave") >= 2)

        print("2) SWD during the wave -> stop, SWD again -> end the round", flush=True)
        cl.flick("B")
        cl.wait(lambda s, p: s.get("kind") == "program" and s.get("step") == 3, 120, "first wave playing")
        time.sleep(2.0)
        hold("D", cl)
        st, _ = cl.wait(lambda s, p: s.get("phase") in ("paused", "error"), 10, "stopped")
        T.check("SWD stops the show", st.get("phase") == "paused", st.get("message", ""))
        T.check("base stays still after SWD", cl.still(1.5))
        hold("D", cl)
        last, pose = cl.round_end(2, timeout=60)
        T.check("second SWD ends the round", last == "ended", last)
        # put the robot back facing front for the next part (as the operator would, with the RC sticks)
        T.run(["ros2", "run", "humanoi_base", "base_move", "turn", f"{-deg(pose):.1f}", "--ros-args",
               "-p", "base.odom_topic:=/wheel_odom"], timeout=60)

        print("3) person next to the robot -> turn waits, then carries on", flush=True)
        cl.mock_cmd("obstacle at 0.05 0.40 0.08")  # someone standing just off the robot's left side
        time.sleep(0.5)
        cl.flick("B")
        t0 = time.monotonic()
        time.sleep(6.0)
        _, p_block = cl.get()
        T.check("turn blocked while the person is there", abs(deg(p_block)) < 6.0, f"{deg(p_block):+.1f}°")
        cl.mock_cmd("obstacle clear")
        last, pose = cl.round_end(3, timeout=300)
        T.check("round 3 finished after the person left", last == "done", f"{last} in {time.monotonic() - t0:.0f} s")
        T.check("round 3 back facing front (±4°)", abs(deg(pose)) < 4.0, f"{deg(pose):+.1f}°")
    except Exception as exc:  # noqa: BLE001
        T.check(f"test crashed: {exc}", False)
    finally:
        for name in list(T.procs):
            T.stop(name)
        cl.destroy_node()
        rclpy.try_shutdown()
    bad = [n for n, ok in T.results if not ok]
    print(f"\n{len(T.results) - len(bad)}/{len(T.results)} passed" + (f" · failed: {bad}" if bad else "") + f" · log: {T.OUT}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
