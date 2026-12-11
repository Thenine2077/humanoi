#!/usr/bin/env bash
# เปิด MoveIt + RViz ของแขน AR4 สองตัวบนหน้าจอ Pi (ดูและคลิกผ่าน Raspberry Pi Connect)
# รันบน Pi นอก container:  bash ~/Humanoi/scripts/arm_moveit.sh   (หรือ arm moveit)
#
# ต้องเปิดระบบแขน (arm start = ar_dual dual_hardware.launch.py) ไว้ก่อน
# ใน RViz: Planning Group เลือก left_arm / right_arm / both_arms -> ลากลูกบอลหรือแท็บ Joints -> Plan & Execute
# = "แขนจริง" ขยับ (MoveIt เช็กการชนแขนกับแขน และแขนกับเสา/หัว/กล้องให้ตอน Plan)
# ปิด: Ctrl+C ในหน้าต่างนี้ (ระบบแขนกับ arm_program ยังเปิดอยู่ต่อ)
set -euo pipefail

# RViz ใน container วาดลงจอ :0 ของ Pi ผ่าน X11 (network_mode: host ทำให้เห็น socket ของจอ)
# แต่ต้องมีคุกกี้ของ session ที่ล็อกอินอยู่ — คุกกี้เปลี่ยนทุกครั้งที่ล็อกอินใหม่ จึงคัดลอกใหม่ทุกครั้ง
# Pi OS keeps it in ~/.Xauthority · Ubuntu (GDM) in $XAUTHORITY = /run/user/<uid>/gdm/Xauthority (also when run over SSH)
xauth_file=""
for f in "${XAUTHORITY:-}" "$HOME/.Xauthority" "/run/user/$(id -u)/gdm/Xauthority"; do
  [ -n "$f" ] && [ -f "$f" ] && { xauth_file=$f; break; }
done
[ -n "$xauth_file" ] || { echo "✗ no X login cookie found (~/.Xauthority or /run/user/$(id -u)/gdm/Xauthority) — log in on the screen first"; exit 1; }
docker cp "$xauth_file" humanoi_ros:/root/.Xauthority

exec docker exec -it -e DISPLAY=:0 -e XAUTHORITY=/root/.Xauthority humanoi_ros /entrypoint.sh \
  ros2 launch ar_dual dual_moveit.launch.py
