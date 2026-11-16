# Rebuilding the Pi from scratch (new SD card)

Use this when the Pi's SD card is lost. Everything needed is on the PC: both repos, the robot data last pulled from the
Pi, the Dockerfile, the firmware and `Desktop\Pi-Backup` (the user's `hailo-apps` from 12 Oct 2026).

The SD card died on 12 Nov 2026. The robot data in the repos is from the last pull (26–29 Oct 2026): anything taught or
calibrated on the Pi after that has to be done again (step 9).

Not recoverable from the PC: motion / incident logs (`ros2_ws/arm_logs`), `~/Humanoi/backups` and `reports`, and the
non-Humanoi folders that lived on the Pi (`hailo_env`, `turret_env`, `Laser Guide`).

Time: about 1.5–2 h, most of it the Docker image build (needs internet the whole time).

---

## 1. Write the SD card (PC)

Raspberry Pi Imager → **Raspberry Pi 5** → **Raspberry Pi OS (64-bit)**, the default Debian 13 *trixie* desktop version
(RViz/MoveIt windows show on the Pi desktop; Lite has none). **Not the Legacy (bookworm) image**: bookworm has no Hailo-10H
packages and only Docker Compose v1 (checked 12 Nov 2026). Use a 64 GB card or larger — the old 29 GB card was always close
to full.

Imager settings (OS customisation), the same as before so the scripts work unchanged:

| Setting | Value |
|---|---|
| Hostname | `EIT-Raspberry-Pi-5` |
| User | `eitlaser` (password from the owner) |
| Wi-Fi | the lab network |
| SSH | on, **public-key only** — paste the PC key `%USERPROFILE%\.ssh\id_ed25519.pub` |
| Locale | Asia/Bangkok, wireless country TH |

Write the password down: on a fresh trixie install `sudo` asks for it (the old Pi didn't), and the only fix for a forgotten
one is flashing again. If SSH wasn't enabled in the Imager, the Pi refuses port 22 — on the Pi's own terminal run
`sudo systemctl enable --now ssh` and append the PC's public key to `~/.ssh/authorized_keys`.

## 2. First login (PC → Pi)

The new install has a new host key, so remove the old one first:

```bash
ssh-keygen -R EIT-Raspberry-Pi-5.local
# on the PC (Git Bash) — also for the Pi's IP if you connect by IP
```

If the `.local` name doesn't resolve from the PC, use the IP shown by `hostname -I` on the Pi; every script takes
`user@host` as its last argument (e.g. `bash scripts/sync_to_pi.sh eitlaser@<ip>`).

```bash
ssh eitlaser@EIT-Raspberry-Pi-5.local
# must log in without a password
```

## 3. Code and robot data (PC → Pi)

```bash
bash scripts/sync_to_pi.sh --dry-run
# on the PC, from the Humanoi folder — lists what will be sent
```

```bash
bash scripts/sync_to_pi.sh
```

A fresh Pi has no robot data, so the sync sends every file in `scripts/site_data.txt` from the PC (taught poses, zero trims,
hand and camera calibration, routes...). This comes first because the setup scripts below arrive with it.

## 4. System packages (Pi)

The Pi has no RTC — wait until the clock is right before using apt (`timedatectl` shows `System clock synchronized: yes`).

```bash
bash ~/Humanoi/scripts/setup_pi_host.sh
# on the Pi's own terminal (asks for the password): docker.io, docker-compose (v2), tmux, git, docker group, arm alias
```

Log in again afterwards (new SSH session) so the docker group applies.

## 5. Docker image and workspace (Pi)

```bash
cd ~/Humanoi && tmux new -d -s build 'docker compose build > ~/Humanoi/docker_build.log 2>&1; echo EXIT=$? >> ~/Humanoi/docker_build.log'
# 40-60 min: ROS 2 Jazzy, Nav2, MoveIt, RViz, Astra camera driver, rustypot, mediapipe, teensy_loader_cli, avrdude
# in tmux so a dropped SSH session doesn't stop it — follow with: tail -f ~/Humanoi/docker_build.log
```

Don't power the Pi off while it builds: an interrupted build starts over.

```bash
docker compose up -d
docker exec humanoi_ros /entrypoint.sh bash -c "cd /humanoi_ws && colcon build --symlink-install"
```

A fresh image already has everything that the old container had installed by hand — no `rebuild_image.sh switch` needed.

## 6. Camera rules and Pi Connect (Pi)

Run the host setup script once more now that the image exists — this time it copies the camera udev rules out of the image
(the old Pi had them; they give `/dev/astra_pro` and `/dev/astrauvc`). If the image has no rules file it skips this; the
container runs privileged, so the camera driver can still open the device.

```bash
bash ~/Humanoi/scripts/setup_pi_host.sh
```

Raspberry Pi Connect (screen sharing for RViz/MoveIt): sign in on the Pi desktop with the owner's account
(`rpi-connect signin`). The event network (`scripts/show-net.sh`) is optional and needs the Wi-Fi details.

## 7. Plug in and check (Pi)

**Arm power OFF while plugging the arm USB cables** (rule since the first Pi died). Then switch the arm power on.

```bash
arm check
# Pi, container vs image, USB devices, robot data — every line should pass
```

```bash
arm ports
# both Teensys must report their names (left / right)
```

```bash
arm hand-scan
# both hand boards answer, servo voltage within 4.8-7.4 V
```

Then the usual start: `arm start` (refuses if a board's zero trims differ from `zero_trims.yaml`), `arm lidar`, `arm tray`
(camera), `arm base`. A Teensy that rebooted forgets its speed limits, and `arm start` / `arm calibrate` set them again.

## 8. Hailo-10H AI HAT (Pi)

Left until last: only YOLO object detection uses it — the arms, hands, games, tray pick and base all work without it.
If `lspci` shows no Hailo device, power the Pi off and check that the HAT and its PCIe ribbon cable are seated.

```bash
bash ~/Humanoi/scripts/setup_pi_hailo.sh
# on the Pi's own terminal: installs hailo-h10-all + hailo-models (HailoRT 5.1.1, same as the old Pi), then asks for a reboot
```

Reboot, then run the same script again: with the card present (`/dev/hailo0`) it checks the YOLO model
(`/usr/share/hailo-models/yolov11m_h10.hef`) and installs + starts the `hailo-yolo-server` service. If the card isn't on
PCIe at all it says so and lists the hardware checks.

Optional: the old Pi forced PCIe Gen 3 with `dtparam=pciex1_gen=3` in `/boot/firmware/config.txt` (if the card later
drops off PCIe, try `pciex1_gen=2`). Only if the Pi is powered from the DC-DC converter instead of the official supply,
also add `usb_max_current_enable=1` (see the power notes).

If the H10 models are missing, the HEFs in `Desktop\Pi-Backup\hailo-apps\resources\models\hailo10h\` are the user's copies
(no `yolov11m_h10` among them, so prefer the package).

## 9. Redo what was lost

- Anything taught or calibrated on the Pi after 29 Oct 2026 (poses, hand calibration, routes, `arm trim`).
- **Pull the robot data back after every teaching session from now on**, so the PC copy never falls behind again:

```bash
bash scripts/pull_site_data.sh
# on the PC, then review git diff in Humanoi and ../ar4 and commit
```
