#!/usr/bin/env bash
# arm — คำสั่งลัดคุมแขน AR4 สองตัว (ซ้าย = แขน 1, ขวา = แขน 2) บน Raspberry Pi (รันนอก container ได้เลย)
# ติดตั้งเป็นคำสั่ง `arm` ด้วย alias ใน ~/.bashrc:  alias arm='bash ~/Humanoi/scripts/arm.sh'
# ดูคำสั่งทั้งหมด:  arm help      คู่มือเต็ม: docs/AR4_ARM_COMMANDS.md
# ระบบสองแขน = แพ็กเกจ ar_dual (โมเดลรวมสองแขน + เสา, ros2_control Teensy สองตัว, MoveIt เช็กการชน)
set -uo pipefail

C=humanoi_ros
# พอร์ต Teensy: หาเองทุกครั้งโดยถามชื่อแขนที่เก็บไว้ในบอร์ด (เฟิร์มแวร์ AR4_ROS2_seq v2 + ar_dual/scripts/ar_ports.py)
# — ย้ายสาย USB ไปพอร์ตไหนของ Pi ก็ได้ (ปิดไฟแขนก่อนถอด/เสียบเสมอ) · ตั้งชื่อครั้งแรก/หลังเปลี่ยนบอร์ด: arm identify
# (Teensy สองตัวรายงานหมายเลข USB ซ้ำกัน 13173040 /dev/serial/by-id จึงแยกไม่ได้ ส่วน by-path ผูกกับพอร์ต)
# บังคับพอร์ตเองได้: LEFT_TEENSY=/dev/serial/by-path/... RIGHT_TEENSY=... arm start
# Nano (CH340) ก็ไม่มีหมายเลขเฉพาะ — ยังไม่ได้ใช้ใน ROS (มือจับ) ยังไม่ได้ทำให้หาเอง
LEFT_TEENSY="${LEFT_TEENSY:-}"
RIGHT_TEENSY="${RIGHT_TEENSY:-}"
MEGA=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_858303033393517150C0-if00
# ค่าฐานล้อของ relay_bridge (encoder_map/signs, ขนาดล้อ) — arm wheel-check บันทึกลงไฟล์นี้
BASE_PARAMS=/humanoi_ws/install/humanoi_base/share/humanoi_base/config/base.yaml
# ลำดับข้อต่อตอน calibrate ทุกข้อ (arm calibrate <แขน> / all · arm recal) — ทีละข้อ ข้อที่เสร็จไปท่าหลัง calibrate
# (ar_dual/config/zero_trims.yaml) ทันทีก่อนข้อถัดไป · ได้จากจำลองการกวาดทุกลำดับในโมเดลแขน+มือ+เสา (6 พ.ย. 2026)
# จากทุกท่าที่สอนไว้ + ท่าที่ J1 ห้อยตอนตัดไฟ (ไม่ชนเลย) + ท่าสุ่ม 300 ท่า/แขน (ชน 4-5% เทียบ 6 5 4 2 3 1 ที่ 8-9%):
# 2 ก่อน (ไฟดับตอนแขนยกเข้าหาตัว หมุนข้อมือก่อน มือชนเสา) · 6 ก่อน 5 (ขวา: ข้อ 5 พับตอนข้อ 6 ค้างปลาย มือชน
# link 4) · 3 หลัง 2 (ข้อ 3 ไปปลาย +52° ตอนแขนยก มือชนเสา) · 1 สุดท้าย (ภาระ J1 = 100% ของ arm j1-load)
# ห้ามรวมข้อ 5 กับ 6 เป็นกลุ่มเดียว (เลขติดกัน "56" = พร้อมกัน) ตอนติดมือ
LEFT_CAL_ORDER="2 6 5 4 3 1"
RIGHT_CAL_ORDER="2 6 5 4 3 1"

ros() { docker exec "$C" /entrypoint.sh "$@"; }          # คำสั่งสั้น ไม่ต้องโต้ตอบ
ros_tty() { docker exec -it "$C" /entrypoint.sh "$@"; }  # คำสั่งที่เปิดค้าง กด Ctrl+C ได้
is_running() { docker exec "$C" pgrep -f "$1" >/dev/null 2>&1; }

# กันชน lidar ชั้น Mega (relay_bridge บอก Mega ทิศที่มีของขวาง) — $1 = noguard หรือว่าง
guard_note() {
  if [ "${1:-}" = noguard ]; then
    echo "! กันชน lidar ปิด (noguard) — รีโมทและ ROS วิ่งชนของได้ ใช้ตอนยกล้อจูน/ทดสอบเท่านั้น"
  else
    echo "กันชน lidar: Mega ไม่ขับเข้าหาของ (ทั้งรีโมทและ ROS) — ต้องเปิด arm lidar ด้วย ไม่งั้นล้อไม่หมุนทุกทิศ"
    echo "  ไม่ใช้ lidar (ยกล้อจูน/ทดสอบ): Ctrl+C แล้วเปิดใหม่โดยเติม noguard เช่น arm base noguard"
    is_running "ldlidar" || echo "  ! lidar ยังไม่เปิด — เปิดอีกหน้าต่าง: arm lidar"
  fi
}

need_container() {
  if ! docker ps --format '{{.Names}}' | grep -qx "$C"; then
    echo "✗ container $C ไม่ได้เปิดอยู่ — สั่ง: cd ~/Humanoi && docker compose up -d"
    exit 1
  fi
}

need_no_system() {  # กันเปิดระบบแขนซ้อนสองชุด / calibrate ขณะระบบแขนถือพอร์ตอยู่ (เคยทำให้แขนขยับมั่ว)
  if is_running ros2_control_node; then
    echo "✗ ระบบแขนเปิดอยู่แล้ว — ห้ามเปิดซ้อน ปิดหน้าต่างเดิมด้วย Ctrl+C หรือสั่ง: arm off"
    exit 1
  fi
}

resolve_ports() {  # เติม LEFT_TEENSY / RIGHT_TEENSY จากชื่อแขนในบอร์ด (ระบบแขนต้องปิดอยู่ บอร์ดถึงตอบ)
  [ -n "$LEFT_TEENSY" ] && [ -n "$RIGHT_TEENSY" ] && return
  local out
  out=$(ros ros2 run ar_dual ar_ports.py) || true
  [ -n "$LEFT_TEENSY" ] || LEFT_TEENSY=$(sed -n 's/.*left=\([^ ]*\).*/\1/p' <<< "$out")
  [ -n "$RIGHT_TEENSY" ] || RIGHT_TEENSY=$(sed -n 's/.*right=\([^ ]*\).*/\1/p' <<< "$out")
}

# พอร์ตของแต่ละแขนที่ arm start หาไว้ (ใน container) — ตอนอีกแขนทำงานอยู่ ห้ามถามชื่อจากทุกบอร์ด
# (บอร์ดที่ ros2_control ใช้อยู่จะได้ข้อความแทรก เคยทำให้แขนขยับมั่ว) จึงใช้พอร์ตที่จำไว้ + เช็กชื่อเฉพาะพอร์ตนั้น
PORTS_CACHE=/tmp/humanoi_arm_ports

save_ports() {
  ros sh -c "printf 'LEFT_TEENSY=%s\nRIGHT_TEENSY=%s\n' '$LEFT_TEENSY' '$RIGHT_TEENSY' > $PORTS_CACHE"
}

cached_port() {  # cached_port <left|right>
  ros cat "$PORTS_CACHE" 2>/dev/null | sed -n "s/^$(echo "$1" | tr a-z A-Z)_TEENSY=//p"
}

cm_running() { is_running "__node:=$1_controller_manager"; }  # ตัวคุมของแขนนั้น (แยกแขนละโปรเซส)

# arm trim แก้ค่าชดเชยในไฟล์ตอนระบบแขนเปิดอยู่ -> บอร์ดยังใช้ค่าเดิม: ตัวเลขที่ teach / goto ตอนนี้จะคลาดเท่าที่แก้
# ธงนี้ (ใน container) กัน teach / goto / run จนกว่าบอร์ดตรงกับไฟล์ (arm zero / arm start / recal เช็กผ่าน)
TRIM_FLAG=/tmp/humanoi_trim_pending_
trim_ok() { ros rm -f "$TRIM_FLAG$1"; }
trim_pending() {  # trim_pending [แขน] — พิมพ์ชื่อแขนที่ค้าง (ไม่มี = exit 1)
  local out
  out=$(ros sh -c "ls $TRIM_FLAG${1:-}* 2>/dev/null" | sed "s#^$TRIM_FLAG##" | tr '\n' ' ')
  [ -n "$out" ] && echo "${out% }"
}
need_no_trim_pending() {  # need_no_trim_pending [แขน]
  local p
  p=$(trim_pending "${1:-}") || return 0
  echo "✗ ค่าชดเชยศูนย์แขน $p เพิ่งแก้ (arm trim) แต่บอร์ดยังใช้ค่าเดิม — ตัวเลขข้อจะคลาดเท่าที่แก้"
  echo "  ใช้ค่าใหม่ก่อน: arm off → arm zero <แขน> → arm start"
  exit 1
}

stop_arm() {  # stop_arm <left|right> — ปิดเฉพาะตัวคุมแขนนั้น (ปล่อยพอร์ต) · Teensy ถือท่าค้างไว้ แขนไม่ตก อีกแขนทำงานต่อ
  cm_running "$1" || return 0
  for n in "$1_controller_manager" "$1_description_publisher"; do
    docker exec "$C" pkill -INT -f "__node:=$n" 2>/dev/null
  done
  for _ in $(seq 1 10); do cm_running "$1" || break; sleep 1; done
  for n in "$1_controller_manager" "$1_description_publisher"; do
    docker exec "$C" pkill -9 -f "__node:=$n" 2>/dev/null
  done
  echo "ปิดตัวคุมแขน$1 แล้ว (แขนค้างท่าเดิม)"
}

need_port() {  # need_port <พอร์ต> <ชื่อแขน>
  if [ -z "$1" ] || [ ! -e "$1" ]; then
    echo "✗ หาบอร์ด Teensy แขน$2 ไม่เจอ — เสียบ USB + เปิดไฟแขน แล้วดู: arm ports"
    echo "  (บอร์ดที่ยังไม่ตั้งชื่อ: arm identify · บอร์ดที่ค้างใน calibrate ต้องปิด-เปิดไฟแขนก่อน)"
    exit 1
  fi
}

arm_name() {  # left|1|ซ้าย -> left · right|2|ขวา -> right
  case "${1:-}" in
    left|l|1|ซ้าย) echo left ;;
    right|r|2|ขวา) echo right ;;
    *) echo "" ;;
  esac
}

need_player() {
  if ! is_running "lib/ar_program/arm_program"; then
    echo "✗ ตัวเล่นโปรแกรมยังไม่เปิด — เปิดอีกหน้าต่างแล้วสั่ง: arm player"
    exit 1
  fi
}

show() { if is_running "$1"; then echo "  ✓ $2"; else echo "  ✗ $2"; fi; }

rps_result() {  # อ่าน "<หุ่น>:<ผู้เล่น>:<ผล>" จาก /rps/result แล้วพิมพ์เป็นภาษาไทย
  local line robot player result
  read -r line || { echo "  ? ไม่ได้ผลภายใน 3 นาที — ดูหน้าต่าง arm rps"; return; }
  IFS=: read -r robot player result <<< "$line"
  declare -A th=([rock]=ค้อน [paper]=กระดาษ [scissors]=กรรไกร [none]="ไม่เห็นมือ")
  case "$result" in
    player_win) result="ผู้เล่นชนะ (หุ่นชูนิ้วโป้ง)" ;;
    robot_win) result="หุ่นชนะ (หุ่นส่ายนิ้ว)" ;;
    draw) result="เสมอ (เป่าใหม่ครบแล้ว)" ;;
    no_player) result="ไม่เห็นมือผู้เล่น — ยื่นมือให้กล้องเห็นตอน ฉุบ" ;;
    stopped) result="หยุดกลางคัน" ;;
  esac
  echo "  หุ่น: ${th[$robot]:-$robot} · ผู้เล่น: ${th[$player]:-$player} → $result"
}

# ---------- arm help ----------
# บรรทัด "## <หมวด> <ชื่อเรียกอื่น...> | <หัวข้อ>" = หัวหมวด · "   arm ..." = คำสั่ง · "   ! ..." = คำเตือน
HELP_TOPICS="setup arm teach play log hand tray base lidar mission show rps"
help_text() {
  cat <<'EOF'
## setup ตั้งค่า | ตั้งค่าบอร์ดแขน (ครั้งแรก / หลังเปลี่ยนบอร์ด — หาพอร์ตจากชื่อในบอร์ด ย้ายสาย USB ได้)
   arm ports                         ดูบอร์ด Teensy ทุกตัว: พอร์ต ชื่อแขน ข้อที่ตั้งกลับทิศ
   arm identify                      ตั้งชื่อบอร์ด: ข้อ 6 หมุนไป-กลับ 10° ทีละบอร์ด ดูว่าแขนไหนขยับ ตอบ l / r
   arm identify <left|right>         หมุนข้อ 6 ของแขนชื่อนั้น เช็กว่าชื่อตรงกับแขนจริง
   arm name <พอร์ต> <left|right>      ตั้งชื่อแขนให้บอร์ดตรงๆ (ถ้ารู้พอร์ตอยู่แล้ว)
   arm dir <left|right> <J1..J6>     ตั้งข้อที่มอเตอร์หมุนกลับด้าน เช่น arm dir right 000010
   arm jog <left|right> <ข้อ> [องศา]   หมุนข้อเดียว ±5° ไม่ต้อง calibrate — เช็กทิศหลังเปลี่ยนมอเตอร์ (ขาแรก = ทางสวิตช์)
   arm zero <left|right>             เขียนค่าชดเชยศูนย์ข้อต่อ (ar_dual/config/zero_trims.yaml) ลงบอร์ด
   arm trim                          ดูค่าชดเชยศูนย์ข้อต่อทั้งสองแขน
   arm trim <left|right> <ข้อ> [องศา]  แก้ค่าชดเชยเอง: จัดข้อให้ตรงด้วยระดับน้ำ แล้วสั่ง (อ่านมุมเอง / ใส่มุมที่อ่านได้)
   ! ห้ามถอด/เสียบ USB ของแขนขณะไฟแขนเปิด — ปิดไฟแขนก่อนเสมอ (Pi 5 เคยเสียจากเรื่องนี้)

## arm แขน | เปิดใช้งานแขน
   arm status                        ดูว่าอะไรเปิดอยู่บ้าง
   arm calibrate <left|right> [ข้อ...]  ทุกข้อทีละขั้น (กด Enter ทีละข้อ ติดมือไว้ได้) · ใส่ข้อ = เฉพาะข้อนั้น เช่น 1
                                     ต้องทำหลังปิดไฟแขน / ถอด USB / แขนชน / สายพานรูด
   arm start [left|right]            เปิดระบบแขน (เปิดค้าง) ไม่ใส่ = สองแขน
   arm player [speed] [nohand]       ตัวเล่นโปรแกรม + ตัวคุมมือ (เปิดค้าง) ค่าเริ่ม 0.19 · nohand = ไม่ต่อมือจริง
   arm recal <left|right> [ข้อ...]    แขนเดียวรูด: ปิดตัวคุมแขนนั้น -> calibrate -> เปิดใหม่ (อีกแขนทำงานต่อ)
   arm reconnect <left|right>        เปิดตัวคุมแขนเดียวใหม่ (ไม่ calibrate) — ตัวคุมหลุดไปแขนเดียว
   arm moveit                        MoveIt + RViz บนจอ Pi — Planning Group: left_arm / right_arm / both_arms
   arm off                           ปิดทุกอย่างของแขน (รวมเกม)
   ! ตัดไฟแขน = ข้อ J1 ร่วงลง ประคองแขนก่อนปิดไฟ

## teach สอน | สอนท่า / สร้างโปรแกรม (หน้าต่างไหนก็ได้)
   arm teach <left|right> <ท่า>       บันทึกท่าปัจจุบันของแขนนั้น (ชื่อท่าซ้ำกันข้ามแขนได้)
   arm program <ชื่อ> <ขั้น...>          แต่ละขั้น <แขนซ้าย>/<แขนขวา>[/<มือซ้าย>[/<มือขวา>]] - = ไม่ขยับ, wait=วินาที
                                     เช่น arm program pick2 act1/act1 act2/- act3/act2 -/act3
                                     ท่ามือ: rock paper scissors point like windup victory nonono relax
   arm show <โปรแกรม>                  ดูโปรแกรมเป็นตาราง ขั้น | แขนซ้าย | แขนขวา (ชื่อโชว์ = เปิดโชว์ ดู arm help show)
   arm list                          ดูท่าทุกแขนและโปรแกรมทั้งหมด
   arm delete <left|right> <ท่า>      ลบท่า (ต้องไม่มีโปรแกรมไหนใช้อยู่)
   arm delete-program <ชื่อ>           ลบโปรแกรม (ท่าในโปรแกรมยังอยู่)
   arm j1-load [left|right]          ภาระน้ำหนักที่ J1 ของทุกท่า (เกิน 100% ของตอน calibrate = เสี่ยงรูด)
   ! teach บอกภาระ J1 ทุกครั้งที่บันทึก — แขนยื่นห่างแกน J1 มาก สายพาน J1 รูดง่าย

## play เล่น | เล่นโปรแกรม
   arm run <โปรแกรม>                 เล่นโปรแกรม รอจนจบแล้วบอกผล (ทุกขั้น แขนที่มีท่าเริ่มและถึงพร้อมกัน)
   arm goto <left|right> <ท่า>        พาแขนเดียวไปท่าเดียว (แก้ท่า: goto -> ปรับใน MoveIt -> teach ชื่อเดิม)
   arm stop                          หยุดโปรแกรมกลางคัน (ทุกแขน)
   arm remote [โปรแกรม] [noguard]    สั่งจากรีโมท (เปิดค้าง): SWB โยกลง = เล่นโปรแกรม (ค่าเริ่ม 1) · SWD โยกลง = หยุด
   ! ไม่มีการเช็กการชนตอน run / goto (รวมสองแขนชนกันเอง) — โปรแกรมใหม่ลองด้วย speed ต่ำก่อนเสมอ

## log บันทึก debug | บันทึกเหตุการณ์ (แขนรูด / ชน) — ไว้หาว่าท่าไหนมีปัญหา
   arm broke <อาการ> [left|right] [j1..j6] [ข้อความ]
                                     จดว่าเกิดอะไร + ท่าก่อนหน้า/ท่าที่กำลังไป (เลือกจากรายการ Enter = ล่าสุด)
                                     อาการ: slipped รูด · hit ชน · stuck ค้าง · dropped ตก · noise เสียง/สั่น · other
   arm broke list                    ดูเหตุการณ์ที่จดไว้
   arm broke report                  สรุป: ท่า/ทางไหนเกิดเรื่องบ่อย ภาระ J1 ตอนนั้น ควรแก้ท่าไหน
   ! ทุกการขยับถูกจดเองตั้งแต่ arm start (motion_log) — ไฟล์ ~/Humanoi/ros2_ws/arm_logs/
   ! หลังรูด ตัวเลขข้อนั้นในระบบผิดแล้ว (มอเตอร์ไม่มี encoder) — arm recal <แขน> <ข้อ> ก่อนใช้ต่อ

## hand มือ | มือ AmazingHand
   arm hand <ท่า> [left|right]        ลองท่ามือตรงๆ (ต้องเปิด arm player อยู่) เช่น arm hand rock
   arm hand-scan                     เช็กบอร์ดมือ: เซอร์โวตอบไหม baud ไหน ไฟเท่าไหร่ (ไม่ขยับ)
   arm hand-side [left|right]        มือ/บอร์ดไหนอยู่แขนไหน (hand_boards.yaml) · มือข้างเดียว: ตั้งชุดมือ
   arm hand-teach [left|right]       จัดท่ามือเอง (1-4 เลือกนิ้ว +/- กำแบ l/r เอียง free ดัดด้วยมือ) save <ชื่อ>
                                     ชื่อซ้ำท่าในตัว (rock paper scissors ...) = ใช้แทน · ปิด arm player ก่อน
   arm hand-calibrate [left|right]   ตั้งค่ากลางนิ้วทีละนิ้ว (ปิดเกม/player ก่อน) — ใช้ค่าใหม่ตอนเปิดครั้งถัดไป
   ! ไฟเซอร์โวมือห้ามเกิน 7.4V — เช็กด้วย arm hand-scan ก่อนสั่งขยับ

## tray กล่อง | หยิบกล่องด้วยกล้อง
   arm tray [marker_size:=0.12]      กล้อง + หาตำแหน่งกล่อง (ป้าย id 1 บนพื้นกล่อง) ดูภาพ /tray/image/compressed
   arm tray-teach [left|right]       สอนหยิบ: แตะ 4-6 ครั้งข้อมือมุมเดิม + จับจริง g (เปิด arm start + arm tray ก่อน)
   arm tray-pick [left|right]        หยิบตามกล้อง (Enter ดูแผน -> y หยิบ · r วางคืน) เปิด start + player + tray ก่อน

## base ฐาน ล้อ | ฐานล้อ (Mega: relay 8 ตัว + encoder 4 ล้อ — docs/wiring_encoders.md)
   arm base [noguard]                เปิดฐานล้อ relay_bridge (เปิดค้าง) + กันชน lidar — ต้องเปิด arm lidar ด้วย
                                     noguard = ไม่กัน ใช้ตอนยกล้อจูน/ทดสอบเท่านั้น
   arm wheel-check                   หมุนทีละล้อ เช็ก encoder ต่อถูกล้อ/นับถูกทิศ แล้วบันทึก (ยกล้อลอยก่อน)
   arm wheel-tune [back] [rpm] [3s]  หมุน 4 ล้อ แสดง rpm บอกลูกบิดไหนเพิ่ม/ลด (Ctrl+C หยุด · 3s = หยุดเอง ใช้บนพื้น)
   arm wheel-tune both [rpm] [3s]    วัดเดินหน้า+ถอย แล้วจูนเดินหน้าตามเป้าแยกล้อ (both 3s = วัดอย่างเดียว ไป-กลับ)
   arm drive <ทิศ> <ระยะ>             วิ่งตามระยะแล้วหยุด: forward back left right (m) · turn 90 (องศา บวก = ซ้าย)
                                     ของขวาง = หยุดรอ · ขยับคันโยก / ปลด SWA / Ctrl+C = หยุดทันที
   ! กันชน: ทิศที่มีของใกล้กว่า 30 cm Mega ไม่ขับ ทั้งรีโมทและ ROS · lidar/Pi ดับ = ห้ามทุกทิศ จนโยก SWA ขึ้น-ลง
   ! รายละเอียด + ขั้นทดสอบ: docs/BASE_SAFETY.md

## lidar แผนที่ map | lidar / แผนที่
   arm lidar                         เปิด lidar (/scan) เปิดค้าง — กันชนและ arm drive ต้องใช้
   arm lidar-check                   lidar หันตรงไหม + ซ้าย/ขวาถูกด้าน (วางขวดหน้าหุ่น 1 m) -> บันทึกมุมเบี้ยว
                                     ตำแหน่ง lidar: humanoi_base/config/lidar_mount.yaml · แก้แล้วเปิด arm lidar ใหม่
   arm map                           ทำแผนที่ (เปิดค้าง เปิด lidar ให้เอง) ขับด้วยรีโมท ดูใน Foxglove
   arm map-save <ชื่อ>                 บันทึกแผนที่ -> humanoi_nav/maps/<ชื่อ>.pgm/.yaml

## mission ภารกิจ | ภารกิจ (หยิบ -> พับแขน -> รอยืนยัน -> ฐานวิ่ง -> วาง) — humanoi_mission/config/missions.yaml
   arm mission                       ดูรายชื่อภารกิจ
   arm mission <ชื่อ>                  เล่น (เปิดค้าง) · เช็กท่า/โปรแกรมก่อนเริ่ม · ฐานวิ่งเฉพาะตอนแขนพับ
                                     รอยืนยัน = โยก SWB · SWD / Ctrl+C = หยุดฐาน + แขน + จบภารกิจ

## show โชว์ | โชว์ทีละรอบ หยิบกล่อง A → B (docs/SHOW.md — config/shows.yaml, routes.yaml)
   arm show                          ดูรายชื่อโชว์ เส้นทาง ระยะจอด
   arm show check <โชว์>              เช็กท่า เส้นทาง ระยะจอด ระบบที่ต้องเปิด (ไม่ขยับ)
   arm show <โชว์>                     เปิดโชว์ (เปิดค้าง) รอคนคุมสั่งทีละรอบ — เช่น arm show ab
                                     SWB / Enter = เริ่มรอบ · ยืนยัน · ทำต่อ  SWD / s = หยุด (อีกครั้ง = จบรอบ)  q = ออก
   arm show route-record <A_to_B>    สอนเส้นทาง: ขับรีโมททีละขา (ตรง / หมุนอยู่กับที่) Enter = บันทึก u = ลบขา
                                     ได้ขากลับ B_to_A ให้เอง · จบเส้นทางห่างโต๊ะ 0.45–0.7 m แล้วให้ dock เข้าไปเอง
   arm show route-set <ชื่อ> "forward 1.2, turn 90"  พิมพ์เส้นทางเอง (m / องศา บวก = ซ้าย)
   arm show dock-save <B>            จอดหุ่นหน้าโต๊ะตรงที่ใช่ แล้วจดระยะที่ lidar เห็น (เปิด base + lidar)
   arm show dock-set <B> <m>         ตั้งระยะจอดเอง (m จากขอบหน้าตัวหุ่น)
   arm show verify [left]            เช็กกล้อง: แขนไปค้างเหนือที่จับกล่อง (ไม่จับ) แล้วกลับ
   arm show test                     ทดสอบตัวคุมโชว์แบบจำลองทั้งชุด (ไม่ขยับของจริง ~8 นาที)
   arm up [left] [โชว์]              เปิดทั้งชุดใน tmux: lidar base แขน player กล้อง โชว์ (ค่าเริ่ม left ab)
                                     none = ยังไม่เปิดโชว์ (ตั้งหน้างาน) · สั่งซ้ำพร้อมชื่อโชว์ = เติมหน้าต่างโชว์
                                     SSH / เน็ตหลุด โชว์ไม่ตาย คุมรีโมทต่อได้ · ดูจอ: tmux attach -t humanoi
   arm down                          ปิดชุดที่เปิดด้วย arm up (แขนค้างท่า ไม่ตัดไฟ)
   ! ก่อนเปิดโชว์: arm start left + arm player + arm tray + arm base + arm lidar · ฐานวิ่งเฉพาะตอนแขนพับ
   ! งานโชว์ใช้ arm up เสมอ — เปิดในหน้าต่าง SSH ธรรมดา เน็ตหลุด = หน้าต่างตาย คุมต่อไม่ได้

## rps เกม game | เกมเป่ายิ้งฉุบ (docs/RPS_GAME.md — สอนท่าตั้งก่อน: arm teach left rps_ready)
   arm rps [camera|random] [nohand]  เปิดเกม (เปิดค้าง แทน arm player) ดูมือผู้เล่นจากกล้อง / สุ่ม
                                     ปรับระยะง้าง: arm rps camera pump_deg:=4 (ค่าเริ่ม 5°)
   arm rps play                      เล่นตาแรก: J1 ขึ้นลง 3 ครั้ง → มือออกท่า → แขนไปท่าโชว์ → แพ้ชูโป้ง ชนะส่ายนิ้ว
                                     ตาต่อไป: ผู้เล่นชูนิ้วชี้ค้างไว้ = เล่นใหม่ (วนได้เรื่อยๆ)
                                     ท่าโชว์ (ไม่บังคับ): arm teach left victory_pose / arm teach left lose_pose
   arm rps stop                      หยุดเกมกลางคัน
EOF
}

show_help() {  # $1 = หมวด (ว่าง = ทั้งหมด) — สีเฉพาะตอนแสดงบนจอ (ส่งต่อ pipe/ไฟล์ = ไม่มีสี)
  local H="" G="" Y="" D="" N=""
  if [ -t 1 ] && [ -z "${NO_COLOR:-}" ]; then
    H=$'\e[1;36m' G=$'\e[1;32m' Y=$'\e[1;33m' D=$'\e[2m' N=$'\e[0m'
  fi
  if [ -z "${1:-}" ]; then
    echo "${H}arm${N} — คำสั่งลัดคุมหุ่น Humanoi บน Pi (รันนอก container) · left = แขน 1 (ซ้ายเมื่อมองจากตัวหุ่น), right = แขน 2"
    echo "${D}ดูทีละหมวด: arm help <หมวด>   ($HELP_TOPICS) · คำสั่งที่ \"เปิดค้าง\" ใช้หน้าต่างละคำสั่ง${N}"
  fi
  help_text | awk -v topic="${1:-}" -v H="$H" -v G="$G" -v Y="$Y" -v D="$D" -v N="$N" '
    /^## / {
      split(substr($0, 4), part, / \| /)
      nk = split(part[1], key, " ")
      show = (topic == "")
      for (i = 1; i <= nk; i++) if (key[i] == topic) show = 1
      if (show) { found = 1; printf "\n%s■ %s%s  %s(arm help %s)%s\n", H, part[2], N, D, key[1], N }
      next
    }
    !show || /^$/ { next }
    /^   ! / { print Y $0 N; next }
    /^   arm / { match($0, /^   arm [^ ]+/); print "   " G substr($0, 4, RLENGTH - 3) N substr($0, RLENGTH + 1); next }
    { print }
    END { if (!found) exit 3 }'
  if [ "${PIPESTATUS[1]}" = 3 ]; then
    echo "✗ ไม่มีหมวด '$1' — มี: $HELP_TOPICS (หรือชื่อไทย เช่น ฐาน แขน มือ)"
    return 1
  fi
}

cmd="${1:-help}"
shift || true
case "$cmd" in help|-h|--help) ;; *) need_container ;; esac  # help ไม่ต้องมี container

case "$cmd" in
  status)
    echo "สถานะ:"
    if is_running ros2_control_node; then
      echo "  (ระบบแขนใช้พอร์ต Teensy อยู่ — ดูบอร์ดได้หลัง arm off ด้วย arm ports)"
    else
      ros ros2 run ar_dual ar_ports.py --list | sed 's/^/  /'
    fi
    show "ar_dual.*dual_hardware" "ระบบสองแขน      (arm start)"
    show "__node:=left_controller_manager" "  ตัวคุมแขนซ้าย   (arm recal/reconnect left)"
    show "__node:=right_controller_manager" "  ตัวคุมแขนขวา    (arm recal/reconnect right)"
    show "ar_hardware_interface ar_hardware.launch" "ระบบแขนเดี่ยวแบบเก่า (ควรปิด: arm off)"
    show "lib/ar_program/motion_log" "  บันทึกการขยับ    (arm broke)"
    show "lib/ar_program/arm_program" "ตัวเล่นโปรแกรม     (arm player)"
    show move_group "MoveIt + RViz      (arm moveit)"
    show "lib/humanoi_base/rc_arm_trigger" "สวิตช์รีโมท        (arm remote)"
    show "lib/humanoi_games/rps_game" "เกมเป่ายิ้งฉุบ      (arm rps)"
    show "lib/humanoi_games/amazinghand_node" "ตัวคุมมือ           (arm player / arm rps)"
    show "lib/humanoi_base/relay_bridge" "relay_bridge (Mega)"
    show "lib/humanoi_mission/show run" "โชว์               (arm show / arm up)"
    command -v tmux >/dev/null && tmux has-session -t humanoi 2>/dev/null \
      && echo "  ✓ ชุดโชว์ใน tmux 'humanoi' ($(tmux list-windows -t humanoi -F '#W' | tr '\n' ' ')) — tmux attach -t humanoi"
    if is_running ros2_control_node; then
      echo "ตัวควบคุม:"
      for a in left right; do  # แยกแขนละตัว (ระบบแบบเก่าใช้ /controller_manager ตัวเดียว)
        cm_running "$a" && ros timeout 10 ros2 control list_controllers -c "/${a}_controller_manager" 2>/dev/null | sed 's/^/  /'
      done
      cm_running left || cm_running right || ros timeout 10 ros2 control list_controllers 2>/dev/null | sed 's/^/  /'
    fi
    ;;

  ports)
    need_no_system
    ros ros2 run ar_dual ar_ports.py --list
    ;;

  name)
    arm=$(arm_name "${2:-}")
    [ $# -ge 2 ] && [ -n "$arm" ] || { echo "ใช้: arm name <พอร์ต จาก arm ports> <left|right>   (ตั้งชื่อแขนเก็บในบอร์ด ทำครั้งเดียว)"; exit 1; }
    need_no_system
    ros ros2 run ar_dual ar_ports.py --name "$1" "$arm"
    ;;

  identify)  # ตั้งชื่อบอร์ดโดยดูว่าแขนไหนขยับ — แทนการถอดสาย USB (ห้ามถอด/เสียบขณะไฟแขนเปิด)
    need_no_system
    if [ $# -ge 1 ]; then
      ros_tty ros2 run ar_dual ar_ports.py --wiggle "$1"
    else
      ros_tty ros2 run ar_dual ar_ports.py --identify
    fi
    ;;

  dir)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { cat <<'EOF'
ใช้: arm dir <left|right> <6 หลัก J1..J6>   ตั้งข้อที่มอเตอร์หมุนกลับด้าน (1 = กลับ) เก็บในบอร์ด
  เช่น  arm dir right 000010   = J5 แขนขวากลับทิศ · arm dir right 000000 = ปกติทุกข้อ
  ใช้เมื่อ calibrate แล้วข้อนั้นหมุนหนีสวิตช์ (ขึ้น FAIL) — ตั้งแล้วต้อง calibrate ข้อนั้นใหม่
EOF
      exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros ros2 run ar_dual ar_ports.py --dir "$port" "$2"
    ;;

  jog)  # หมุนข้อเดียวไป-กลับ ไม่ต้อง calibrate — เช็กทิศมอเตอร์หลังเปลี่ยนมอเตอร์/ไดรเวอร์ (ar_ports.py --jog)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [[ "${2:-}" =~ ^[1-6]$ ]] || { cat <<'EOF'
ใช้: arm jog <left|right> <ข้อ 1-6> [องศา=5] [รอบ=1]   หมุนข้อนั้นไปทางสวิตช์ -> กลับ -> อีกทาง -> กลับ
  ไม่ต้อง calibrate ก่อน · ขาแรกต้องหมุนเข้าหาสวิตช์ ถ้าหมุนหนี = มอเตอร์กลับทิศ ห้าม calibrate (แก้: arm dir)
  เช่น  arm jog right 1   = J1 แขนขวา ±5° (หลังเปลี่ยนมอเตอร์ J1)
EOF
      exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros_tty ros2 run ar_dual ar_ports.py --jog "$port" "$2" "${3:-5}" "${4:-1}"
    ;;

  zero)  # เขียนค่าชดเชยศูนย์ข้อต่อ (ar_dual/config/zero_trims.yaml) ลงบอร์ด — เฟิร์มแวร์ AR4_ROS2_seq v3
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "ใช้: arm zero <left|right>   เขียนค่าชดเชยศูนย์จาก ar_dual/config/zero_trims.yaml ลงบอร์ด"; exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros ros2 run ar_dual ar_zero.py "$port" "$arm" --apply && trim_ok "$arm"
    ;;

  trim)  # ค่าชดเชยศูนย์ข้อต่อ: ดู / แก้เองจากมุมที่วัดได้ — ar_dual/scripts/ar_trim.py
    arm=""
    if [ $# -ge 1 ]; then
      arm=$(arm_name "$1")
      if [ -z "$arm" ] || { [ $# -ge 2 ] && ! [[ "$2" =~ ^[1-6]$ ]]; } || [ $# -gt 3 ]; then
        cat <<'EOF'
ใช้: arm trim                          ดูค่าชดเชยศูนย์ข้อต่อทั้งสองแขน
     arm trim <left|right> <ข้อ>          ข้อนั้นตรงจริงอยู่ตอนนี้ (จัดด้วยระดับน้ำใน MoveIt) — อ่านมุมเอง แล้วแก้ค่าชดเชย
     arm trim <left|right> <ข้อ> <องศา>    พิมพ์มุมที่ระบบแสดงตอนข้อนั้นตรงจริงเอง เช่น arm trim right 5 3.2
     arm trim <left|right> <ข้อ> =<ค่า>    ตั้งค่าชดเชยข้อนั้นตรงๆ เช่น arm trim right 5 =-17
EOF
        exit 1
      fi
      shift
    fi
    mark=/tmp/humanoi_trim_changed   # ar_trim.py เขียนไฟล์นี้เมื่อแก้ค่าจริง (ดู / ยกเลิก = ไม่มี)
    ros rm -f "$mark"
    tty=-i; [ -t 0 ] && tty=-it
    docker exec $tty -e AR_TRIM_MARK="$mark" "$C" /entrypoint.sh ros2 run ar_dual ar_trim.py ${arm:+"$arm"} "$@" || exit $?
    ros test -f "$mark" || exit 0
    ros rm -f "$mark"
    if is_running ros2_control_node; then
      ros touch "$TRIM_FLAG$arm"
      echo "ค่าใหม่ยังไม่อยู่ในบอร์ด — ระบบแขนที่เปิดอยู่ยังใช้ค่าเดิม (teach / goto / run ถูกกันไว้จนกว่าจะทำ):"
      echo "  arm off  →  arm zero $arm  →  arm start   (แล้วเปิด arm moveit ใหม่ — ลิมิตใน MoveIt เลื่อนตามค่าใหม่)"
    else
      resolve_ports
      port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
      if [ -z "$port" ]; then
        ros touch "$TRIM_FLAG$arm"
        echo "หาบอร์ดแขน $arm ไม่เจอ (ไฟแขนปิด?) — เปิดไฟแขนแล้ว: arm zero $arm"; exit 1
      fi
      ros ros2 run ar_dual ar_zero.py "$port" "$arm" --apply && trim_ok "$arm" \
        && echo "เขียนลงบอร์ดแล้ว — เปิดระบบ: arm start (ไม่ต้อง calibrate ใหม่)"
    fi
    ;;

  calibrate)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "ใช้: arm calibrate <left|right> [all | ข้อ เช่น 1 | ลำดับเอง เช่น 2 6 5 4 3 1]   (ทีละแขน)"; exit 1; }
    shift
    th=ซ้าย; [ "$arm" = right ] && th=ขวา
    if is_running ros2_control_node; then
      # อีกแขนทำงานต่อได้ แต่ตัวคุมของแขนนี้ต้องปิด และห้ามถามชื่อทุกบอร์ด -> ใช้พอร์ตที่ arm start จำไว้
      # (ar_calibrate เช็กชื่อบอร์ดที่พอร์ตนั้นก่อนขยับ)
      if cm_running "$arm" || ! { cm_running left || cm_running right; }; then
        echo "✗ ตัวคุมแขน$th เปิดอยู่ — คาลิเบรตแขนเดียวโดยอีกแขนทำงานต่อ: arm recal $arm · หรือปิดทั้งหมด: arm off"
        exit 1
      fi
      port=$(cached_port "$arm")
    else
      resolve_ports
      port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    fi
    order=("$@")
    if [ ${#order[@]} -eq 0 ] || [ "${order[*]}" = all ]; then  # ทุกข้อ = ลำดับที่เช็กแล้วว่ามือไม่ชน
      default=$LEFT_CAL_ORDER; [ "$arm" = right ] && default=$RIGHT_CAL_ORDER
      read -r -a order <<< "$default"
    fi
    need_port "$port" "$th"
    cat <<EOF
=== CALIBRATE แขน$th — ลำดับ: ${order[*]} (ทีละขั้น หยุดรอ Enter ก่อนทุกขั้น) ===
 • แต่ละข้อวิ่งไปชนสวิตช์ ถอยออก แล้วไปท่าหลัง calibrate (ar_dual/config/zero_trims.yaml) ทันที
   ก่อนข้อถัดไปหมุน — ข้อมือตรงก่อนหมุนข้อ 4 มือจึงไม่กวาดเข้าหาตัวแขน · ข้อที่ไม่ได้ทำไม่ขยับ
 • ดูให้แน่ใจว่าแขนที่ขยับคือแขน$th (ครั้งแรกหลังย้ายสาย) — ไม่ใช่ หรือมือจะชน ให้ปิดไฟแขนทันที
 • รอบแขนต้องโล่ง สาย USB หย่อนพ้นรัศมีแขน (J1 หมุนไปถึง −170°) อีกแขนต้องไม่อยู่ในทาง
 • Ctrl+C ตอนรอ Enter = หยุดก่อนขั้นนั้น · ระหว่างข้อกำลังหมุน Ctrl+C หยุดแขนไม่ได้ ต้องปิดไฟแขน
 • ถ้า USB หลุดกลางทางไม่เป็นไร — แขนทำต่อเอง โปรแกรมจะรอจนเสร็จ
EOF
    ros_tty ros2 run ar_dual ar_calibrate.py "$port" --arm "$arm" --step "${order[@]}" \
      && echo "เสร็จแล้ว — calibrate ข้ออื่น/อีกแขน หรือเปิดระบบ: arm start"
    ;;

  start)
    need_no_system
    left_hw=real; right_hw=real
    case "${1:-}" in
      "") ;;
      left|l|1|ซ้าย) right_hw=mock ;;
      right|r|2|ขวา) left_hw=mock ;;
      *) echo "ใช้: arm start [left|right]   (ไม่ใส่ = สองแขน, left/right = แขนเดียว อีกแขนเป็นแบบจำลอง)"; exit 1 ;;
    esac
    resolve_ports
    [ "$left_hw" = real ] && need_port "$LEFT_TEENSY" ซ้าย
    [ "$right_hw" = real ] && need_port "$RIGHT_TEENSY" ขวา
    # ค่าชดเชยศูนย์ในบอร์ดต้องตรงกับไฟล์ ไม่งั้นท่าที่สอนไว้จะไปผิดที่ (เช่นแฟลชบอร์ดใหม่แล้วลืม arm zero)
    [ "$left_hw" = real ] && { ros ros2 run ar_dual ar_zero.py "$LEFT_TEENSY" left || exit 1; trim_ok left; }
    [ "$right_hw" = real ] && { ros ros2 run ar_dual ar_zero.py "$RIGHT_TEENSY" right || exit 1; trim_ok right; }
    save_ports  # ไว้ให้ arm recal / reconnect ใช้ตอนอีกแขนทำงานอยู่
    echo "เปิดระบบแขน (ซ้าย=$left_hw ${LEFT_TEENSY:+@ $LEFT_TEENSY} · ขวา=$right_hw ${RIGHT_TEENSY:+@ $RIGHT_TEENSY})"
    echo "ปล่อยหน้าต่างนี้เปิดไว้ ปิดด้วย Ctrl+C · แขนต้อง calibrate แล้ว ไม่งั้นตำแหน่งที่ระบบเห็นจะผิด"
    echo "แขนเดียวรูด/หลุด: arm recal <แขน> (คาลิเบรตใหม่) หรือ arm reconnect <แขน> — อีกแขนทำงานต่อ"
    echo "เกิดเรื่อง (รูด/ชน) พิมพ์ arm broke slipped ทันที — จดท่าก่อนหน้า/ท่าที่ไปไว้วิเคราะห์"
    ros_tty ros2 launch ar_dual dual_hardware.launch.py left_port:="${LEFT_TEENSY:-none}" \
      right_port:="${RIGHT_TEENSY:-none}" left_hw:=$left_hw right_hw:=$right_hw
    ;;

  recal|reconnect)  # แขนเดียว: ปิดตัวคุมแขนนั้น -> (recal = คาลิเบรต) -> เปิดตัวคุมแขนนั้นใหม่ในหน้าต่างนี้ · อีกแขนทำงานต่อ
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "ใช้: arm $cmd <left|right>$([ "$cmd" = recal ] && echo ' [all | ข้อ เช่น 1]')"; exit 1; }
    shift
    th=ซ้าย; [ "$arm" = right ] && th=ขวา
    if ! is_running "lib/joint_state_publisher/joint_state_publisher"; then
      echo "✗ ระบบแขนยังไม่เปิด (หรือเปิดแบบเก่าที่แยกแขนไม่ได้) — arm off แล้ว arm start"; exit 1
    fi
    port=$(cached_port "$arm")
    need_port "$port" "$th"
    if is_running "lib/ar_program/arm_program"; then
      echo "หมายเหตุ: ตัวเล่นโปรแกรมเปิดอยู่ — โปรแกรมที่สั่งแขน$th จะล้มจนกว่าแขนจะกลับมา (แขนอื่นใช้ได้ปกติ)"
    fi
    stop_arm "$arm"
    trap 'echo; echo "✗ ยกเลิก — ตัวคุมแขน$th ยังปิดอยู่ เปิดกลับ: arm reconnect $arm"; exit 130' INT
    if [ "$cmd" = recal ]; then
      bash "$0" calibrate "$arm" "$@" || { echo "✗ คาลิเบรตไม่สำเร็จ — ตัวคุมแขน$th ยังปิดอยู่ (เปิด: arm reconnect $arm)"; exit 1; }
    fi
    trap - INT
    ros ros2 run ar_dual ar_zero.py "$port" "$arm" || exit 1  # เช็กชื่อบอร์ด + ค่าชดเชยก่อนเปิด
    trim_ok "$arm"
    echo "เปิดตัวคุมแขน$th @ $port — ปล่อยหน้าต่างนี้เปิดไว้ · Ctrl+C = ปิดเฉพาะแขน$th"
    ros_tty ros2 launch ar_dual arm_hardware.launch.py arm:="$arm" hw:=real port:="$port"
    ;;

  player)
    if is_running "lib/ar_program/arm_program"; then
      echo "✗ ตัวเล่นโปรแกรมเปิดอยู่แล้ว"; exit 1
    fi
    if is_running "lib/humanoi_games/rps_game"; then
      echo "✗ เกมเปิดอยู่ (สั่งแขนเดียวกัน + ใช้พอร์ตมือ) — ปิดหน้าต่าง arm rps ก่อน"; exit 1
    fi
    speed=0.19; hand=true
    for a in "$@"; do case "$a" in nohand) hand=false ;; *) speed=$a ;; esac; done
    if [ "$hand" = true ] && { is_running "lib/humanoi_games/hand_calibrate" || is_running "lib/humanoi_games/hand_teach"; }; then
      echo "✗ arm hand-calibrate / hand-teach เปิดอยู่ (ใช้พอร์ตมือ) — ปิดก่อน หรือ arm player $speed nohand"; exit 1
    fi
    echo "เปิดตัวเล่นโปรแกรม speed=$speed rad/s + ตัวคุมมือ (มือจริง: $hand) — ปล่อยหน้าต่างนี้เปิดไว้ ปิดด้วย Ctrl+C"
    ros_tty ros2 launch humanoi_games player.launch.py speed:="$speed" hand:="$hand"
    ;;

  hand)  # ลองท่ามือตรงๆ — ต้องมีตัวคุมมือเปิดอยู่ (arm player หรือ arm rps)
    names=$(ros ros2 run ar_program teach --hand-names 2>/dev/null | tr '\n' ' ')  # ท่าในตัว + ท่าที่สอนเอง
    g="${1:-}"; arm=$(arm_name "${2:-left}")
    if [ -z "$g" ] || [[ " $names " != *" $g "* ]] || [ -z "$arm" ]; then
      echo "ใช้: arm hand <ท่า> [left|right]   ท่า: $names"; exit 1
    fi
    topic=/hand/gesture; th=ซ้าย
    [ "$arm" = right ] && topic=/right_hand/gesture && th=ขวา
    # มีตัวคุมมือฟังอยู่ไหม (มือบนแขนขวายังไม่มี — หัวข้อนี้เผื่อมือที่สอง)
    if ! ros ros2 topic info "$topic" 2>/dev/null | grep -q "Subscription count: [1-9]"; then
      echo "✗ ไม่มีตัวคุมมือบนแขน$th ($topic) — เปิด arm player ก่อน"; exit 1
    fi
    ros timeout 10 ros2 topic pub --once -w 1 "$topic" std_msgs/msg/String "{data: $g}" >/dev/null 2>&1 \
      && echo "มือ$th -> $g" || echo "✗ ส่งไม่ถึงตัวคุมมือ ($topic)"
    ;;

  moveit)
    if ! is_running ros2_control_node; then
      echo "✗ เปิดระบบแขนก่อน (arm start)"; exit 1
    fi
    exec bash "$HOME/Humanoi/scripts/arm_moveit.sh"
    ;;

  remote)
    # SWB โยกลง = เล่นโปรแกรม, SWD โยกลง = หยุดแขน (ดู humanoi_base/rc_arm_trigger.py)
    prog=1; noguard=""
    for a in "$@"; do if [ "$a" = noguard ]; then noguard=noguard; else prog="$a"; fi; done
    if is_running "lib/humanoi_base/rc_arm_trigger"; then
      echo "✗ ตัวรับสวิตช์รีโมทเปิดอยู่แล้ว"; exit 1
    fi
    if ! is_running "lib/ar_program/arm_program"; then
      echo "! ตัวเล่นโปรแกรมยังไม่เปิด — โยกสวิตช์แล้วจะเห็นผลบนจอ แต่แขนยังไม่ขยับ (เปิดด้วย arm player)"
    fi
    echo "SWB โยกลง = เล่นโปรแกรม '$prog' · SWD โยกลง = หยุดแขน · ปิดด้วย Ctrl+C"
    if is_running "lib/humanoi_base/relay_bridge"; then
      ros_tty ros2 run humanoi_base rc_arm_trigger --ros-args -p program_swb:="$prog"
    else
      [ -e "$MEGA" ] || { echo "✗ ไม่เจอ Mega ($MEGA) — เสียบ USB ของ Mega เข้า Pi"; exit 1; }
      guard_note "$noguard"
      gp=""; [ -n "$noguard" ] && gp="-p guard.enabled:=false"
      # เปิด relay_bridge (คุยกับ Mega) คู่กันไปด้วย Ctrl+C ปิดทั้งคู่
      ros_tty bash -c "ros2 run humanoi_base relay_bridge --ros-args --params-file $BASE_PARAMS -p port:=$MEGA $gp & \
        ros2 run humanoi_base rc_arm_trigger --ros-args -p program_swb:=$prog; kill %1 2>/dev/null"
    fi
    ;;

  base)  # ฐานล้อ: relay_bridge คุย Mega (relay 8 ตัว + encoder 4 ล้อ) — /cmd_vel -> ล้อ, /wheel_states, /wheel_odom
    if is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ relay_bridge เปิดอยู่แล้ว (arm base หรือ arm remote) — ใช้ตัวนั้นได้เลย"; exit 1
    fi
    [ -e "$MEGA" ] || { echo "✗ ไม่เจอ Mega ($MEGA) — เสียบ USB ของ Mega เข้า Pi"; exit 1; }
    guard_args=(); [ "${1:-}" = noguard ] && guard_args=(-p guard.enabled:=false)
    echo "เปิดฐานล้อ (relay_bridge) — ปล่อยหน้าต่างนี้เปิดไว้ ปิดด้วย Ctrl+C"
    echo "ROS ขับล้อได้เมื่อรีโมทเปิด + SWA ลง + ปล่อยคันโยก · ขยับคันโยก = รีโมทแย่งคุมทันที"
    guard_note "${1:-}"
    ros_tty ros2 run humanoi_base relay_bridge --ros-args --params-file "$BASE_PARAMS" -p port:="$MEGA" "${guard_args[@]}"
    ;;

  lidar)  # lidar STL-19P (/scan) + TF base_footprint -> laser_link (โมเดลแขนไม่มีฐาน จึงส่ง TF เอง)
    if is_running "ldlidar"; then echo "✗ lidar เปิดอยู่แล้ว (arm lidar / arm map)"; exit 1; fi
    port=$(ros sh -c 'ls /dev/serial/by-id/ 2>/dev/null | grep -i cp210 | head -1')
    [ -n "$port" ] || { echo "✗ ไม่เจอ lidar (ชิป CP2102) — เสียบ USB ของ lidar"; exit 1; }
    echo "เปิด lidar @ /dev/serial/by-id/$port — ปล่อยหน้าต่างนี้เปิดไว้ ปิดด้วย Ctrl+C"
    ros_tty ros2 launch humanoi_description lidar.launch.py standalone:=true port:="/dev/serial/by-id/$port"
    ;;

  lidar-check)  # lidar หันตรงไหม + ซ้าย/ขวาถูกด้านไหม -> มุมเบี้ยวลง humanoi_base/config/lidar_mount.yaml
    is_running "ldlidar" || { echo "✗ เปิด lidar ก่อน: arm lidar (อีกหน้าต่าง)"; exit 1; }
    ros_tty ros2 run humanoi_base lidar_check
    ros chown 1000:1000 /humanoi_ws/src/humanoi_base/config/lidar_mount.yaml 2>/dev/null || true
    ;;

  map)  # ทำแผนที่: lidar -> scan_mask -> rf2o (เดาการเคลื่อนที่จาก lidar ไม่ต้องมี encoder) + slam_toolbox
    if is_running "ldlidar"; then echo "✗ lidar เปิดอยู่แล้ว (arm lidar / arm map) — ปิดหน้าต่างนั้นก่อน"; exit 1; fi
    port=$(ros sh -c 'ls /dev/serial/by-id/ 2>/dev/null | grep -i cp210 | head -1')
    [ -n "$port" ] || { echo "✗ ไม่เจอ lidar (ชิป CP2102) — เสียบ USB ของ lidar เข้า Pi"; exit 1; }
    fox=true; is_running "foxglove_bridge" && fox=false
    cat <<EOF
ทำแผนที่ — ขับหุ่นช้าๆ ด้วยรีโมทให้ทั่วพื้นที่ (ปล่อยหน้าต่างนี้เปิดไว้)
 • ดูแผนที่ระหว่างทำ: Foxglove บน PC -> ws://$(hostname -I | cut -d' ' -f1):8765 · 3D panel, Display frame = map, เปิด /map /scan
 • วิ่งตรงเป็นช่วงๆ หมุนทีละน้อย (หมุนเร็ว = หลุด) · เลียบผนัง · วนกลับจุดเริ่มให้แผนที่ปิดวง
 • ทำตอนคนน้อย (คนเดินผ่าน = จุดเปื้อน) · เสร็จแล้วอีกหน้าต่าง: arm map-save <ชื่อ> แล้วค่อย Ctrl+C ที่นี่
EOF
    ros_tty ros2 launch humanoi_nav real_slam.launch.py lidar_port:="/dev/serial/by-id/$port" foxglove:=$fox
    ;;

  map-save)
    [ $# -eq 1 ] && [[ "$1" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "ใช้: arm map-save <ชื่อ เช่น office>   (a-z 0-9 _ -)"; exit 1; }
    is_running "slam_toolbox" || { echo "✗ ยังไม่ได้ทำแผนที่ — arm map ก่อน"; exit 1; }
    out=/humanoi_ws/src/humanoi_nav/maps/$1
    ros ros2 run nav2_map_server map_saver_cli -f "$out" --ros-args -p save_map_timeout:=10.0 \
      && echo "✓ บันทึกแล้ว: ~/Humanoi/ros2_ws/src/humanoi_nav/maps/$1.pgm + $1.yaml"
    ;;

  drive)  # ฐานวิ่งตามระยะ / หมุนตามมุม แล้วหยุด (encoder วัดระยะ + lidar กันชน) — humanoi_base/base_move.py
    [ $# -eq 2 ] || { echo "ใช้: arm drive <forward|back|left|right> <m>  หรือ  arm drive turn <องศา, บวก = ซ้าย>"; exit 1; }
    if ! is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ เปิดฐานล้อก่อน: arm base (อีกหน้าต่าง)"; exit 1
    fi
    ros_tty ros2 run humanoi_base base_move "$1" "$2"
    ;;

  mission)  # ลำดับงาน หยิบ -> พับแขน -> รอยืนยัน (SWB) -> ฐานวิ่ง -> วาง — humanoi_mission (config/missions.yaml)
    if is_running "lib/humanoi_base/rc_arm_trigger"; then
      echo "✗ arm remote เปิดอยู่ (SWB จะสั่งโปรแกรมซ้อน) — ปิดหน้าต่างนั้นก่อน"; exit 1
    fi
    ros_tty ros2 run humanoi_mission mission "$@"
    ;;

  wheel-check|wheel-tune)  # เช็ก encoder ทีละล้อ / จูนลูกบิดความเร็ว 4 ล้อ — humanoi_base/wheel_tune.py
    if ! is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ เปิดฐานล้อก่อน: arm base (อีกหน้าต่าง)"; exit 1
    fi
    if ! is_running "guard.enabled:=false" && ! is_running "ldlidar"; then
      echo "✗ กันชน lidar เปิดอยู่แต่ไม่มี lidar — Mega ห้ามล้อทุกทิศ"
      echo "  ยกล้อลอย: ปิด arm base แล้วเปิด arm base noguard · บนพื้น: เปิด arm lidar อีกหน้าต่าง"; exit 1
    fi
    if [ "$cmd" = wheel-check ]; then
      ros_tty ros2 run humanoi_base wheel_tune check
      ros chown 1000:1000 /humanoi_ws/src/humanoi_base/config/base.yaml 2>/dev/null || true  # บันทึกจาก container = root
    else
      extra=()
      for a in "$@"; do
        case "$a" in
          back|ถอย) extra+=(--back) ;;
          both|สองทาง) extra+=(--both) ;;  # วัดสองทิศครั้งเดียว แล้วจูนเดินหน้าตามเป้าแยกล้อ
          [0-9]*s) extra+=(--seconds "${a%s}") ;;  # เช่น 3s = หมุน 3 วิแล้วหยุดเอง (จูนบนพื้น) · both 3s = ไป 3 กลับ 3
          *[0-9]*) extra+=(--target "$a") ;;
          *) echo "ใช้: arm wheel-tune [back|both] [rpm เป้าหมาย] [วินาที เช่น 3s]"; exit 1 ;;
        esac
      done
      ros_tty ros2 run humanoi_base wheel_tune tune "${extra[@]}"
    fi
    ;;

  run|goto)
    if [ "$cmd" = goto ]; then
      arm=$(arm_name "${1:-}")
      [ -n "$arm" ] && [ $# -ge 2 ] || { echo "ใช้: arm goto <left|right> <ชื่อท่า>   (ดูชื่อด้วย arm list)"; exit 1; }
      target="@$arm:$2"; what="แขน $arm ไปท่า '$2'"
    else
      [ $# -ge 1 ] || { echo "ใช้: arm run <ชื่อโปรแกรม>   (ดูชื่อด้วย arm list)"; exit 1; }
      target="$1"; what="เล่นโปรแกรม '$1'"
    fi
    need_player
    need_no_trim_pending
    echo "$what ... (หยุดฉุกเฉิน: arm stop หรือปิดสวิตช์ไฟแขน)"
    ros bash -c "timeout 600 ros2 topic echo /arm/done --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
      ros2 topic pub --once /arm/run std_msgs/msg/String \"{data: '$target'}\" >/dev/null; wait \$E" \
      | sed -n 's/^\(.*:ok\)$/  ✓ \1/p; s/^\(.*:\(error\|stopped\|rejected\).*\)$/  ✗ \1/p' \
      | grep . || echo "  ? ไม่ได้รับผลภายใน 10 นาที — ดูหน้าต่าง arm player"
    ;;

  rps)  # เกมเป่ายิ้งฉุบ (ros2_ws/src/humanoi_games) — คู่มือ docs/RPS_GAME.md
    case "${1:-}" in
      play)
        is_running "lib/humanoi_games/rps_game" || { echo "✗ เปิดเกมก่อน (อีกหน้าต่าง): arm rps"; exit 1; }
        echo "เป่า-ยิ้ง-ฉุบ! ... (หยุด: arm rps stop หรือปิดสวิตช์ไฟแขน)"
        ros bash -c "timeout 180 ros2 topic echo /rps/result --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
          ros2 topic pub --once /rps/play std_msgs/msg/Empty '{}' >/dev/null; wait \$E" | rps_result
        ;;
      stop)
        ros ros2 topic pub --once /rps/stop std_msgs/msg/Empty "{}" >/dev/null && echo "ส่งคำสั่งหยุดเกมแล้ว"
        ;;
      ""|camera|random|topic|nohand|*:=*)
        player=camera; hand=true; extra=()
        for a in "$@"; do
          case "$a" in
            camera|random|topic) player=$a ;;
            nohand) hand=false ;;
            *:=*) extra+=("$a") ;;  # ส่งต่อให้ rps.launch.py เช่น pump_deg:=4
            *) echo "✗ ไม่รู้จัก '$a' — ดู: arm rps help"; exit 1 ;;
          esac
        done
        is_running ros2_control_node || { echo "✗ เปิดระบบแขนก่อน (arm start left)"; exit 1; }
        if is_running "lib/ar_program/arm_program"; then
          echo "✗ ตัวเล่นโปรแกรมเปิดอยู่ (สั่งแขนเดียวกัน + ใช้พอร์ตมือ) — ปิดหน้าต่าง arm player ก่อน"; exit 1
        fi
        if is_running "lib/humanoi_games/rps_game"; then echo "✗ เกมเปิดอยู่แล้ว — เล่น: arm rps play"; exit 1; fi
        camera=true; is_running astra_camera && camera=false  # กล้องเปิดอยู่แล้ว (เช่นจาก yolo) ไม่ต้องเปิดซ้ำ
        echo "เปิดเกมเป่ายิ้งฉุบ (ผู้เล่น: $player · มือ: $hand ${extra[*]}) — ปล่อยหน้าต่างนี้เปิดไว้ ปิดด้วย Ctrl+C"
        echo "เล่น 1 ตา: arm rps play (อีกหน้าต่าง) · ต้องสอนท่าตั้งก่อน: arm teach left rps_ready"
        ros_tty ros2 launch humanoi_games rps.launch.py player:="$player" hand:="$hand" camera:="$camera" "${extra[@]}"
        ;;
      *)
        cat <<'EOF'
ใช้: arm rps [camera|random|topic] [nohand] [ชื่อ:=ค่า ...]   เปิดเกม (เปิดค้าง)
       camera = ดูมือผู้เล่นจากกล้อง (ค่าเริ่ม) · random = สุ่มแทนผู้เล่น (ทดสอบ) · nohand = ไม่ต่อมือจริง
       ปรับได้ เช่น pump_deg:=4 (ระยะง้างข้อ 1: 5° = 8.6 วินาที, 4° = 7.7, 3° = 6.7) · robot_choice:=rock
     arm rps play                           เล่น 1 ตา รอจนจบแล้วบอกผล
     arm rps stop                           หยุดเกมกลางคัน
EOF
        exit 1 ;;
    esac
    ;;

  tray)  # กล้อง + หาตำแหน่งกล่องจากป้าย ArUco id 1 (humanoi_vision tray.launch.py) — ดูภาพ /tray/image/compressed
    if is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ ตัวหากล่องเปิดอยู่แล้ว"; exit 1
    fi
    if is_running "lib/astra_camera/astra_camera_node"; then  # กล้องเปิดได้ทีละโปรแกรม
      echo "✗ กล้องถูกเปิดอยู่โดยโปรแกรมอื่น (hand_eye_calibrate / yolo / arm rps) — ปิดหน้าต่างนั้นก่อน"
      echo "  หรือใช้กล้องตัวที่เปิดอยู่: arm tray camera:=false"; exit 1
    fi
    ros_tty ros2 launch humanoi_vision tray.launch.py "$@"
    ;;

  tray-teach)  # สอนหยิบกล่องแบบทางลัด: ท่าแตะหาทิศกล้อง + ท่าจับจริง (humanoi_vision tray_teach)
    if ! is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ เปิดตัวหากล่องก่อน (อีกหน้าต่าง): arm tray"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "ใช้: arm tray-teach [left|right]"; exit 1; }
    ros_tty ros2 run humanoi_vision tray_teach --ros-args -p arm:="$arm"
    ;;

  tray-pick)  # หยิบกล่องตามกล้อง ด้วยท่าจับที่สอนไว้ (humanoi_vision tray_pick) — ดูแผนก่อน ยืนยันแล้วค่อยขยับ
    if ! is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ เปิดตัวหากล่องก่อน (อีกหน้าต่าง): arm tray"; exit 1
    fi
    if ! is_running ros2_control_node; then
      echo "✗ ระบบแขนยังไม่เปิด — arm start left ก่อน"; exit 1
    fi
    if ! is_running "lib/humanoi_games/amazinghand_node"; then
      echo "✗ ตัวคุมมือยังไม่เปิด — arm player ก่อน (ใช้สั่งนิ้ว tray_grip0 / tray_grip)"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "ใช้: arm tray-pick [left|right]"; exit 1; }
    ros_tty ros2 run humanoi_vision tray_pick --ros-args -p arm:="$arm"
    ;;

  hand-side)  # ชุดมือที่ใส่อยู่ (right = ชุดมือขวาตัวแรก, left = ชุดมือซ้าย) — ID 1-8 เหมือนกัน แยกเองไม่ได้
    f=/humanoi_ws/src/humanoi_games/config/hand_side
    boards=/humanoi_ws/src/humanoi_games/config/hand_boards.yaml
    if ros test -f "$boards"; then  # มือสองข้าง: บอร์ด/ชุดมือของแต่ละแขนอยู่ในไฟล์นี้ — hand-side ไม่ใช้แล้ว
      echo "มือของแต่ละแขนตั้งใน $boards (ผูกด้วยหมายเลขบอร์ด):"
      ros grep -E "^(left|right):" "$boards" | sed 's/^/  /'
      echo "  แก้ไฟล์นั้นถ้าย้ายชุดมือ/บอร์ด · ดูหมายเลขบอร์ดที่เสียบอยู่: arm hand-scan"
      exit 0
    fi
    case "${1:-}" in
      "")
        side=$(ros cat "$f" 2>/dev/null || echo right)
        echo "ชุดมือตอนนี้: $side   (เปลี่ยน: arm hand-side left|right)" ;;
      left|right)
        if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach" \
          || is_running "lib/humanoi_games/hand_calibrate"; then
          echo "✗ มีโปรแกรมใช้มืออยู่ (arm player / arm rps / hand-teach / hand-calibrate) — ปิดก่อนแล้วค่อยเปลี่ยน"; exit 1
        fi
        ros sh -c "mkdir -p ${f%/*} && echo $1 > $f" && echo "ตั้งเป็นชุดมือ$([ "$1" = left ] && echo ซ้าย || echo ขวา) แล้ว" \
          "— ค่าคาลิเบรตและท่าที่สอนแยกตามชุดมือ" ;;
      *) echo "ใช้: arm hand-side [left|right]"; exit 1 ;;
    esac
    ;;

  hand-scan)  # เช็กบอร์ดมือทุกตัว: servo ID ไหนตอบ baud ไหน ไฟเท่าไหร่ (อ่านอย่างเดียว) — humanoi_games/hand_scan.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach"       || is_running "lib/humanoi_games/hand_calibrate"; then
      echo "✗ มีโปรแกรมใช้พอร์ตมืออยู่ (arm player / arm rps / hand-teach / hand-calibrate) — ปิดก่อน"; exit 1
    fi
    ros_tty ros2 run humanoi_games hand_scan
    ;;

  hand-teach)  # จัดท่ามือเอง (จ็อกทีละนิ้ว / ปล่อยให้ดัดด้วยมือ) แล้วบันทึก — humanoi_games/hand_teach.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_calibrate"; then
      echo "✗ มีโปรแกรมใช้พอร์ตมืออยู่ (arm player / arm rps / arm hand-calibrate) — ปิดก่อน"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "ใช้: arm hand-teach [left|right]   (มือบนแขนไหน)"; exit 1; }
    ros_tty ros2 run humanoi_games hand_teach --arm "$arm"
    ;;

  hand-calibrate)  # ตั้งค่ากลางนิ้ว (MiddlePos) ของมือ AmazingHand ด้วยตา — humanoi_games/hand_calibrate.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach"; then
      echo "✗ มีโปรแกรมใช้พอร์ตมืออยู่ (arm player / arm rps / arm hand-teach) — ปิดก่อน"; exit 1
    fi
    arm=left
    case "${1:-}" in left|l|1|ซ้าย|right|r|2|ขวา) arm=$(arm_name "$1"); shift ;; esac
    ros_tty ros2 run humanoi_games hand_calibrate --arm "$arm" "$@"
    ;;

  stop)
    ros ros2 topic pub --once /arm/stop std_msgs/msg/Empty "{}" >/dev/null && echo "ส่งคำสั่งหยุดแล้ว (ทุกแขน)"
    ;;

  list)
    ros ros2 run ar_program teach --list
    ;;

  show)  # โชว์ทีละรอบ (humanoi_mission show / show_setup — config/shows.yaml, routes.yaml) · ชื่อโปรแกรม = ตารางโปรแกรม (เดิม)
    sub="${1:-}"
    case "$sub" in
      "")
        ros ros2 run humanoi_mission show list
        echo "ดูตารางโปรแกรมแขน: arm show <ชื่อโปรแกรม> · คำสั่งทั้งหมด: arm help show"
        ;;
      check)
        [ $# -ge 2 ] || { echo "ใช้: arm show check <ชื่อโชว์>"; exit 1; }
        ros ros2 run humanoi_mission show check "$2"
        ;;
      route-record|route-set|dock-save|dock-set|verify)
        case "$sub" in
          route-record|dock-save)
            is_running "lib/humanoi_base/relay_bridge" || { echo "✗ เปิดฐานล้อก่อน: arm base (อีกหน้าต่าง)"; exit 1; } ;;
        esac
        if [ "$sub" = dock-save ] && ! is_running "ldlidar"; then
          echo "✗ เปิด lidar ก่อน: arm lidar (อีกหน้าต่าง)"; exit 1
        fi
        ros_tty ros2 run humanoi_mission show_setup "$@"
        docker exec "$C" chown 1000:1000 /humanoi_ws/src/humanoi_mission/config/routes.yaml 2>/dev/null
        ;;
      test)  # ทดสอบตัวคุมโชว์แบบจำลองทั้งชุด (ROS_DOMAIN_ID แยก ไม่กวนระบบจริง) — tools/show_sim
        [ -d "$HOME/Humanoi/tools/show_sim" ] || { echo "✗ ไม่มี ~/Humanoi/tools/show_sim"; exit 1; }
        docker exec "$C" rm -rf /tmp/show_sim && docker cp "$HOME/Humanoi/tools/show_sim" "$C:/tmp/show_sim" >/dev/null \
          && ros_tty bash /tmp/show_sim/run_show_tests.sh
        ;;
      *)
        if docker exec "$C" python3 -c 'import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
sys.exit(0 if sys.argv[2] in (d.get("shows") or {}) else 1)' \
             /humanoi_ws/src/humanoi_mission/config/shows.yaml "$sub" 2>/dev/null; then
          if is_running "lib/humanoi_base/rc_arm_trigger"; then
            echo "✗ arm remote เปิดอยู่ (SWB จะสั่งโปรแกรมซ้อน) — ปิดหน้าต่างนั้นก่อน"; exit 1
          fi
          if is_running "lib/humanoi_mission/show run" || is_running "lib/humanoi_mission/mission"; then
            echo "✗ โชว์ / ภารกิจเปิดอยู่อีกหน้าต่าง — ปิดก่อน (q หรือ Ctrl+C)"; exit 1
          fi
          ros_tty ros2 run humanoi_mission show run "$sub"
          docker exec "$C" chown -R 1000:1000 /humanoi_ws/arm_logs 2>/dev/null
        else
          ros ros2 run ar_program teach --show "$sub"  # ไม่ใช่ชื่อโชว์ = ดูโปรแกรมเป็นตาราง (คำสั่งเดิม)
        fi
        ;;
    esac
    ;;

  teach)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { echo "ใช้: arm teach <left|right> <ชื่อท่า>   (บันทึกท่าปัจจุบันของแขนนั้น)"; exit 1; }
    need_no_trim_pending "$arm"
    ros ros2 run ar_program teach "$2" --arm "$arm"
    ;;

  program)
    [ $# -ge 2 ] || { cat <<'EOF'
ใช้: arm program <ชื่อโปรแกรม> <ขั้น1> <ขั้น2> ...
  แต่ละขั้น = <แขนซ้าย>/<แขนขวา>[/<มือซ้าย>[/<มือขวา>]]   ใช้ - ถ้าไม่ขยับ   wait=วินาที = รอ
  ท่ามือ: rock paper scissors point like windup victory nonono relax
  แขนกับมือในขั้นเดียวกันขยับพร้อมกัน — ให้แขนถึงก่อนแล้วค่อยกำ: แยกขั้น act1/- แล้ว -/-/rock
  เช่น  arm program pick2 act1/act1 act2/- act3/act2 -/act3 wait=1.0 rest/rest
        arm program grab act1/- -/-/rock act2/-/paper
EOF
      exit 1; }
    ros ros2 run ar_program teach --program "$@"
    ;;

  delete)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { echo "ใช้: arm delete <left|right> <ชื่อท่า>"; exit 1; }
    ros ros2 run ar_program teach --delete "$2" --arm "$arm"
    ;;

  delete-program)
    [ $# -ge 1 ] || { echo "ใช้: arm delete-program <ชื่อโปรแกรม>"; exit 1; }
    ros ros2 run ar_program teach --delete-program "$1"
    ;;

  j1-load)  # ภาระน้ำหนักแขนที่ J1 ของทุกท่า เทียบตอน calibrate — ar_program/j1_load.py
    arm=$(arm_name "${1:-}")
    ros ros2 run ar_program teach --j1-load ${arm:+--arm "$arm"}
    ;;

  broke)  # จดเหตุการณ์ (รูด/ชน/...) + การขยับที่เกี่ยวข้องจาก motion_log — ar_program/broke.py
    [ $# -ge 1 ] || { ros ros2 run ar_program broke --help; exit 1; }
    if [ -t 0 ]; then ros_tty ros2 run ar_program broke "$@"; else ros ros2 run ar_program broke "$@"; fi
    docker exec "$C" chown -R 1000:1000 /humanoi_ws/arm_logs 2>/dev/null  # ไฟล์จาก container เป็นของ root
    ;;

  off)
    echo "ปิดทุกอย่างของแขน (แขนค้างที่ท่าปัจจุบัน)..."
    for p in "ros2 launch ar_program" "ros2 launch ar_dual" "ros2 launch ar_gz_bringup" \
             "ros2 launch ar_hardware_interface" "lib/humanoi_base/rc_arm_trigger" "ar_calibrate.py" \
             "ros2 launch humanoi_games"; do
      docker exec "$C" pkill -INT -f "$p" 2>/dev/null
    done
    for _ in $(seq 1 15); do
      is_running ros2_control_node || is_running move_group || is_running "lib/ar_program/arm_program" \
        || is_running "lib/humanoi_games" || break
      sleep 1
    done
    for p in ros2_control_node move_group lib/ar_program/arm_program lib/ar_program/motion_log spawner rviz2 \
             lib/humanoi_games \
             "__node:=left_description_publisher" "__node:=right_description_publisher" \
             lib/joint_state_publisher/joint_state_publisher; do
      docker exec "$C" pkill -9 -f "$p" 2>/dev/null
    done
    bash "$0" status
    ;;

  up)  # เปิดชุดโชว์ใน tmux (lidar base แขน player กล้อง โชว์) — เน็ต / SSH หลุด โปรแกรมไม่ตาย คุมด้วยรีโมทต่อได้
    command -v tmux >/dev/null || { echo "✗ ยังไม่มี tmux — ติดตั้งครั้งเดียว (ต้องมีเน็ต): sudo apt install tmux"; exit 1; }
    S=humanoi
    arm=$(arm_name "${1:-left}"); show_name="${2:-ab}"
    [ -n "$arm" ] || { echo "ใช้: arm up [left|right] [ชื่อโชว์ | none]   (ค่าเริ่ม: left ab · none = ยังไม่เปิดโชว์)"; exit 1; }
    me="bash $(realpath "$0")"
    win() {  # win <ชื่อ> <คำสั่ง arm...> — จบ/พังแล้วหน้าต่างค้างไว้ให้อ่าน
      local name=$1; shift
      local cmdline="$me $*; echo; read -r -p '[$name] จบแล้ว — Enter = ปิดหน้าต่างนี้' _"
      if tmux has-session -t "$S" 2>/dev/null; then tmux new-window -t "$S" -n "$name" "$cmdline"
      else tmux new-session -d -s "$S" -n "$name" "$cmdline"; fi
    }
    wait_for() {  # wait_for <pattern> <ชื่อ> <วินาที>
      for _ in $(seq 1 "$3"); do is_running "$1" && return 0; sleep 1; done
      echo "✗ $2 ไม่ขึ้นใน $3 วินาที — ดูหน้าต่างนั้น: tmux attach -t $S"; return 1
    }
    if tmux has-session -t "$S" 2>/dev/null; then  # เปิดอยู่แล้ว (เช่น arm up left none ตอนตั้งหน้างาน) -> เติมโชว์
      if [ "$show_name" != none ] && ! tmux list-windows -t "$S" -F '#W' | grep -qx show; then
        win show show "$show_name"
        tmux select-window -t "$S:show"
        echo "✓ เพิ่มหน้าต่างโชว์ $show_name — รอ SWB · ดู: tmux attach -t $S"
      else
        echo "ชุดโชว์เปิดอยู่แล้ว — ดู: tmux attach -t $S · ปิด: arm down"
      fi
      exit 0
    fi
    cat <<EOF
เปิดชุดโชว์ใน tmux '$S' (แขน$([ "$arm" = left ] && echo ซ้าย || echo ขวา) · โชว์ $show_name):
  lidar → base → arm start $arm → player → tray$([ "$show_name" != none ] && echo " → show $show_name")
 • แขนต้อง calibrate แล้ว (ไฟแขนไม่ได้ดับหลัง calibrate) · กล่องวางที่ A · หุ่นจอดหน้าโต๊ะ A
 • เปิดเสร็จ คุมด้วยรีโมทได้เลย (SWB เริ่ม/ยืนยัน · SWD หยุด) ไม่ต้องมีโน้ตบุ๊ก
 • ดูหน้าจอ: tmux attach -t $S (Ctrl+B แล้ว n = หน้าต่างถัดไป · Ctrl+B แล้ว d = ออกโดยไม่ปิด)
EOF
    read -r -p "พร้อมแล้วกด Enter (ยกเลิก Ctrl+C) " _
    win lidar lidar;  wait_for ldlidar "lidar" 20 || exit 1
    win base base;    wait_for "lib/humanoi_base/relay_bridge" "ฐานล้อ" 20 || exit 1
    win arms start "$arm"; wait_for "__node:=${arm}_controller_manager" "ระบบแขน" 40 || exit 1
    sleep 8  # ตัวคุมแขนโหลด controller
    win player player; wait_for "lib/ar_program/arm_program" "ตัวเล่นโปรแกรม" 30 || exit 1
    win tray tray;    wait_for "lib/humanoi_vision/tray_detector" "กล้อง/ตัวหากล่อง" 40 || exit 1
    if [ "$show_name" = none ]; then
      echo "✓ เปิดครบ (ยังไม่เปิดโชว์) — ตั้งหน้างานต่อได้ · เปิดโชว์ทีหลัง: arm up $arm <ชื่อโชว์>"; exit 0
    fi
    sleep 5
    win show show "$show_name"
    tmux select-window -t "$S:show"
    echo "✓ เปิดครบแล้ว — โชว์รอ SWB · ดู: tmux attach -t $S · ปิดทั้งชุด: arm down"
    ;;

  down)  # ปิดชุดโชว์ที่เปิดด้วย arm up (Ctrl+C ทีละหน้าต่าง ย้อนลำดับ) — แขนค้างท่าเดิม ไม่ตัดไฟ
    S=humanoi
    command -v tmux >/dev/null && tmux has-session -t "$S" 2>/dev/null || { echo "ไม่มีชุดโชว์เปิดอยู่ (arm up)"; exit 0; }
    for w in show tray player arms base lidar; do
      tmux list-windows -t "$S" -F '#W' | grep -qx "$w" || continue
      echo "ปิด $w ..."
      tmux send-keys -t "$S:$w" C-c
      sleep 3
    done
    tmux kill-session -t "$S" 2>/dev/null
    bash "$0" status
    ;;

  help|-h|--help)
    show_help "${1:-}"
    ;;

  *)
    echo "✗ ไม่รู้จักคำสั่ง 'arm $cmd'"
    if [[ "$cmd" =~ ^[a-z][a-z-]+$ ]]; then  # คำสั่งที่ขึ้นต้นเหมือนกัน
      hits=$(help_text | grep -E "^   arm ${cmd:0:3}" || true)
      [ -n "$hits" ] && { echo "ชื่อคล้ายกัน:"; echo "$hits"; }
    fi
    echo "ดูทั้งหมด: arm help · ทีละหมวด: arm help <หมวด> ($HELP_TOPICS)"
    exit 1
    ;;
esac
