# CLAUDE.md

Humanoi: two AR4 arms with AmazingHand hands on a mecanum base, ROS 2 Jazzy in Docker on a Raspberry Pi 5.

**Read [`docs/HANDOFF.md`](docs/HANDOFF.md) first** — it has the current hardware state, the PC ↔ Pi workflow, safety rules,
known gotchas, open work and how to run the tests. [`README.md`](README.md) is the public overview.

Ground rules:
- The arm packages and Teensy firmware are in the companion repo `../ar4` ([humanoi-ar4-arm](https://github.com/Thenine2077/humanoi-ar4-arm)); keep both folders side by side.
- Both repos are public: never commit secrets, passwords, email addresses or IP addresses.
- `~/Humanoi` on the Pi is not a git clone. Code goes PC → Pi with `scripts/sync_to_pi.sh`; data taught on the robot comes
  back with `scripts/pull_site_data.sh` and is committed from the PC.
- Confirm with the owner before anything that moves hardware or flashes firmware. Never ask them to unplug an arm's USB
  while the arm is powered.
- The owner chats in Thai. Code comments, docs and CLI messages are English, except the printable manual in `docs/manual` (Thai).
- Commit and push only when asked.
- PC tooling: WSL is `wsl -d Ubuntu-24.04` (the default distro has no ROS); on Windows set `PYTHONIOENCODING=utf-8` before
  Python scripts that print Thai.
