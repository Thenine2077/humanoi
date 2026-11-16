# Running the robot from a notebook instead of the Pi

A stand-in for the Raspberry Pi: an x86-64 notebook with **Ubuntu 24.04** runs the same Docker image, the same `arm` CLI
and the same robot data as the Pi. Arms, hands, base, lidar and camera all work. The only thing missing is YOLO object
detection, because it needs the Pi's Hailo card.

Why this exists: since 13 Nov 2026 the rebuilt Pi drops every USB device 1–3 s after it connects. This happens on all
ports and on both USB controllers, and it survived a full power cut. The same boards and cables stay connected on the PC,
and no software on the Pi touches the ports. The cause is still unknown.

---

## 0. Choosing the machine

| | |
|---|---|
| **OS** | Ubuntu 24.04 LTS desktop, installed on the disk (dual-boot is fine). A live USB loses everything at power-off |
| **Disk** | ≥ 40 GB free. The image is ~4 GB, plus build cache |
| **USB** | 7 robot devices: 2 Teensy, Mega, lidar, Astra camera, 2 hand boards (+ the Nano). Use a USB hub **with its own power supply** |
| **Internet** | For the whole image build (40–60 min on a notebook) |

**A Windows-only notebook isn't a good stand-in.** WSL can only reach USB through usbipd: Teensys over usbip were slow and
dropped (see the header of `scripts/arm_pc.sh`), and the Astra camera's video stream rarely survives it. On Windows the
existing PC path works for the **arms only**: WSL + `scripts/arm_pc.sh`, with the hands simulated and no base, lidar or
camera. For everything else, install Ubuntu 24.04 next to Windows.

## 1. Install Ubuntu and SSH (notebook)

Install Ubuntu 24.04 with any user name. Then, on the notebook:

```bash
sudo apt update && sudo apt install -y openssh-server
```

Stop the notebook from sleeping while it drives the robot: Settings → Power → Automatic suspend **off**, and keep it on
its charger. Lid closed = suspend by default. To keep it running with the lid shut, set `HandleLidSwitch=ignore` (and
`HandleLidSwitchExternalPower=ignore`) in `/etc/systemd/logind.conf`, then reboot.

## 2. Code and robot data

The PC (`Desktop\Humanoi` + `Desktop\ar4`) is the source of truth, so send everything from the PC the same way as to the Pi.
This includes uncommitted work and the robot data in `scripts/site_data.txt`.

1. Put the PC's public key on the notebook: append `%USERPROFILE%\.ssh\id_ed25519.pub` (from the PC) to
   `~/.ssh/authorized_keys` on the notebook.
2. On the PC (Git Bash, in the Humanoi folder), check that it logs in without a password, then sync:

```bash
ssh <user>@<notebook-ip> true
```

```bash
bash scripts/sync_to_pi.sh <user>@<notebook-ip>
# every script takes user@host as its last argument — the same command that feeds the Pi
```

No network between the two? Copy both folders to the notebook (e.g. `~/src/Humanoi` and `~/src/ar4`, side by side, with
`ar4` named exactly that). Install the PC key for the notebook user itself (`ssh-keygen`, then append `~/.ssh/id_ed25519.pub`
to `~/.ssh/authorized_keys`), and sync locally:
`bash ~/src/Humanoi/scripts/sync_to_pi.sh $USER@localhost`. Never run the robot from the copy itself — `~/Humanoi` is the
deployed copy, like on the Pi.

A plain `git clone` of both repos from GitHub works too and is the simplest with no PC around: clone them side by
side (`~/src/Humanoi`, `~/src/ar4`) and sync locally as above. It has everything that was pushed, robot data included.

## 3. System packages (notebook)

```bash
bash ~/Humanoi/scripts/setup_pi_host.sh
# docker, docker compose v2, tmux, git, docker + dialout groups, the arm alias
# on Ubuntu also: removes brltty and masks ModemManager (both grab USB serial boards right after plug-in)
```

Log out and back in (or reboot) so the groups apply.

## 4. Docker image and workspace (notebook)

```bash
cd ~/Humanoi && tmux new -d -s build 'docker compose build > ~/Humanoi/docker_build.log 2>&1; echo EXIT=$? >> ~/Humanoi/docker_build.log'
# follow with: tail -f ~/Humanoi/docker_build.log
```

```bash
docker compose up -d
docker exec humanoi_ros /entrypoint.sh bash -c "cd /humanoi_ws && colcon build --symlink-install"
```

```bash
bash ~/Humanoi/scripts/setup_pi_host.sh
# again, now that the image exists: copies the camera udev rules out of it
```

The Dockerfile is the Pi's, unchanged. `ros:jazzy-ros-base` and the pip packages exist for x86-64 too. The same image was
test-built on the PC (Docker Desktop, amd64).

## 5. Screen windows (RViz, MoveIt, camera views)

The scripts open windows on `DISPLAY=:0` from inside the container. Ubuntu 24.04's default desktop is Wayland and runs X apps
through XWayland. Allow the container's root user once per login:

```bash
xhost +SI:localuser:root
```

If windows still don't appear, pick "Ubuntu on Xorg" on the login screen (gear icon).

## 6. Plug in and check

**Before the first connection**, apply the same rule as for any new computer. With the arm powered and the notebook
**not** connected, measure **0 V** between the arm USB cable's 5 V and GND. Then measure between the notebook's USB shell
and the robot's GND, both switched on and the cable not yet plugged: it must be ~0 V. A notebook on its charger is tied to
the mains earth, and the robot supply may not be.

**Arm power OFF while plugging the arm USB cables.** Then:

```bash
arm check
# the Pi-only lines (power/throttling, event hotspot, Hailo) show as notes, not failures
```

```bash
arm ports
# both Teensys report left / right
```

```bash
arm hand-scan
# both hand boards answer, servo voltage within 4.8-7.4 V
```

From here the commands are the same as on the Pi: `arm start`, `arm lidar`, `arm base`, `arm tray`, `arm rps camera`,
`arm up demo` … (see `arm help`).

## 7. What differs from the Pi

- **No YOLO:** the `hailo-yolo-server` service and the `humanoi_vision` YOLO node need the Hailo card. Tray pick uses ArUco
  markers and the rock-paper-scissors camera uses mediapipe, so neither needs YOLO.
- **Pi-only items** don't apply: `setup_pi_hailo.sh`, `vcgencmd`, `/boot/firmware/config.txt`, Raspberry Pi Connect. For
  remote screen access use Ubuntu's own Remote Desktop (Settings → System → Remote Desktop).
- **The Teensy and Mega firmware are unchanged.** `teensy_loader_cli` and `avrdude` are in the image, so flashing works the
  same as from the Pi.

## 8. Taught data comes back to the PC

The notebook now holds the robot data, so after every teaching or calibration session run, on the PC:

```bash
bash scripts/pull_site_data.sh <user>@<notebook-ip>
# then review git diff in Humanoi and ../ar4 and commit
```

Do the same before moving back to the Pi, then `sync_to_pi.sh` to the Pi.

---

## Prompt for an AI assistant on the notebook

Paste this into Claude Code on the notebook, and fill in the `<…>` parts (or let it ask).

```text
You're setting up this notebook to run the Humanoi robot (two AR4 arms + AmazingHand hands + mecanum base, ROS 2 Jazzy
in Docker) in place of its Raspberry Pi, whose USB ports keep dropping devices. Reply to me in Thai.

The code: clone https://github.com/Thenine2077/humanoi to ~/src/Humanoi and
https://github.com/Thenine2077/humanoi-ar4-arm to ~/src/ar4 (side by side; the arm folder must be named exactly "ar4").
They include the robot's taught data — treat them as the source of truth.

1. Read ~/src/Humanoi/CLAUDE.md and docs/HANDOFF.md (section 0 = where things stand) first, then follow
   docs/NOTEBOOK_HOST.md step by step. With no PC on the network: install openssh-server, give this user a key that
   logs in to itself, then bash ~/src/Humanoi/scripts/sync_to_pi.sh $USER@localhost builds the deployed copy ~/Humanoi.
2. First check the machine: `cat /etc/os-release` must be Ubuntu 24.04 on x86-64, installed (not a live USB), with
   ≥ 40 GB free. If it's Windows, stop and tell me (see section 0 of the guide) — don't try usbipd for the full robot.
3. Anything needing sudo: I type the password myself. Put sudo steps in the repo scripts or give me the exact command;
   never ask for or type my password.
4. The deployed copy is ~/Humanoi (built by scripts/sync_to_pi.sh), not the source folders.
5. Safety — these are hard rules:
   - Never plug or unplug an arm's USB while the arm power is on (a Pi died that way). Ask me to switch arm power off
     before any cable change.
   - Before the first connection, have me do the 0 V measurements in section 6 of the guide.
   - Ask me before anything that moves hardware (calibrate, jog, start, run, base, flashing firmware) — I'm at the robot,
     you aren't. Read-only checks (arm check, arm ports, arm hand-scan, lsusb, journalctl) are fine.
6. Both GitHub repos are public: never commit secrets, passwords, email addresses or IP addresses. Commit or push only
   when I ask. Commit as the GitHub account Thenine2077 with its noreply address (GitHub → Settings → Emails shows
   it; set git config user.name / user.email in both repos — ask me for it), and end commit messages with a
   Co-Authored-By line for the assistant. Taught data: bash scripts/pull_site_data.sh $USER@localhost from
   ~/src/Humanoi brings it into the clones — then commit it when I ask.
7. The goal after setup is the greet show (docs/GREET_SHOW.md): arm up greet left <programs>.
8. When done, report: which steps passed, what arm check / arm ports / arm hand-scan show, and anything that differs from
   the guide (fix the guide if it's wrong).
```
