รูปสำหรับคู่มือ docs/manual/HUMANOI_MANUAL.html — วางไฟล์ชื่อตามนี้ (.jpg หรือ .png) แล้วเปิดคู่มือใหม่

รูป ปก     cover.jpg                                [รูปถ่าย] หน้าปก
         รูปหุ่นสวยๆ เต็มตัวหรือกำลังทำงาน ภาพแนวตั้งจะพอดีหน้าปกที่สุด
รูป 1.1    overview-robot-front.jpg                 [รูปถ่าย] หุ่น Humanoi ทั้งตัว
         ถ่าย: หุ่นทั้งตัวจากด้านหน้าเฉียง 45° เห็นฐาน แขนสองข้าง มือ และ lidar · ติดป้ายชี้ส่วนประกอบหลัก
รูป 1.3    system-wiring.png                        [แผนผัง] ผังเดินสายทั้งระบบ
         ส่งออกจาก docs/SYSTEM_WIRING.pdf (วาดใน VectorCraft) · แก้ผังแล้วส่งออกใหม่ทับชื่อเดิม
รูป 2.1    safety-exhibition-area.jpg               [รูปถ่าย] การกั้นพื้นที่ในงานจัดแสดง
         ถ่าย: พื้นที่งานจริงที่กั้นเส้นแล้ว เห็นจุด A จุด B ทางวิ่ง และตำแหน่งคนคุมรีโมท
รูป 3.2    pi-connect-terminal.jpg                  [ภาพหน้าจอ] The Pi desktop via Raspberry Pi Connect, with a terminal
         Screenshot: the Raspberry Pi Connect Screen sharing window showing the Pi desktop · circle the Terminal icon (&gt;_) in the top-left bar · one terminal window open with arm status typed in
รูป 3.3    pi-arm-status.jpg                        [ภาพหน้าจอ] arm status output with the arm system and program player running
         Screenshot: a terminal on the Pi after arm status while arm start and arm player are running · show both ✓ and ✗ lines and the controller list at the end · use a dark terminal with text large enough to read when printed on A4
รูป 3.4    pi-foxglove-connection.jpg               [ภาพหน้าจอ] Connecting Foxglove on the PC to the Pi on port 8765
         Screenshot: Foxglove's connection dialog on the PC with Foxglove WebSocket selected and ws://EIT-Raspberry-Pi-5.local:8765 in the URL field · if possible, pair it with a shot after connecting, with an Image panel showing /tray/image/compressed
รูป 3.5    pi-rebuild-check.jpg                     [ภาพหน้าจอ] rebuild_image.sh check output when ready to build a new image
         Screenshot: a terminal on the Pi after bash ~/Humanoi/scripts/rebuild_image.sh check · show the free-disk line, the "Dockerfile matches the PC" line and the running-ROS-programs line
รูป 3.6    pi-usb-devices.jpg                       [รูปถ่าย] The Raspberry Pi 5 on the robot and its connected USB devices
         Photo: straight on at the Pi 5's USB ports (show the Hailo card on the board too if possible) · put paper labels on each cable: left arm Teensy, right arm Teensy, left/right hand boards (Waveshare), Astra Pro camera, base Mega, lidar · if there is a USB hub, show the hub's power cable
รูป 4.1    startup-terminal-windows.jpg             [ภาพหน้าจอ] ตัวอย่างการจัดหน้าต่าง terminal ตอนเล่นภารกิจ
         จับภาพหน้าจอ: หน้าต่าง terminal 6 ช่องที่เปิด arm start / player / tray / lidar / base / mission พร้อมกัน แต่ละช่องเห็นชื่อคำสั่งชัด
รูป 4.2    startup-remote-layout.jpg                [รูปถ่าย] ปุ่มและคันโยกของรีโมทที่ใช้
         ถ่าย: รีโมท FS-ST8 จากด้านหน้า ติดป้าย: คันโยกขวา (เดินหน้า/ถอย, สไลด์), คันโยกซ้าย (หมุน), SWA, SWB, SWD
รูป 5.1    arm-overview-left-right.jpg              [รูปถ่าย] แขนซ้าย (แขน 1) และแขนขวา (แขน 2) เรียกตามด้านของตัวหุ่น
         ถ่าย: หุ่นทั้งตัวจากด้านหลัง (ให้ซ้าย-ขวาของภาพตรงกับซ้าย-ขวาของหุ่น) เห็นแขนทั้งสองบนเสาชัด ติดป้าย "left = แขน 1" ที่แขนซ้าย และ "right = แขน 2" ที่แขนขวา พร้อมลูกศรชี้ทิศ "หน้าหุ่น"
รูป 5.2    arm-joints-j1-j6.jpg                     [แผนผัง] ตำแหน่งข้อต่อ J1–J6 ของแขน AR4 หนึ่งข้าง
         วาด: แขน AR4 หนึ่งข้างแบบเส้นตามที่ติดอยู่บนเสาจริง ระบุ J1 (โคนแขน) J2 (ไหล่) J3 (ศอก) J4 J5 J6 (ข้อมือ) พร้อมลูกศรโค้งบอกแกนหมุนของแต่ละข้อ และวาดมือ AmazingHand ที่ปลาย J6
รูป 5.3    arm-power-switch.jpg                     [รูปถ่าย] สวิตช์ไฟแขน ใช้ตัดไฟเมื่อฉุกเฉิน
         ถ่าย: สวิตช์ไฟแขนบนตัวหุ่น สองภาพ ภาพแรกมุมกว้างให้เห็นว่าอยู่ตรงไหนของหุ่น ภาพที่สองระยะใกล้ให้เห็นตำแหน่งเปิด/ปิด ติดป้าย "สวิตช์ไฟแขน — หยุดฉุกเฉิน"
รูป 5.4    arm-usb-backfeed-check.jpg               [รูปถ่าย] วัดไฟย้อนที่หัว USB-A ของสายแขน ต้องได้ 0V
         ถ่าย: มัลติมิเตอร์ตั้งย่าน DC V สายวัดแตะขาริมสองข้างของหัว USB-A (5V และ GND) หน้าจอมิเตอร์อ่านได้ 0.00 V ระยะใกล้พอเห็นขาในหัว USB ติดป้ายขา "5V" และ "GND"
รูป 5.5    arm-calibrate-limit-switch.jpg           [รูปถ่าย] ลิมิตสวิตช์ของข้อต่อ จุดอ้างอิงตอน calibrate
         ถ่าย: ลิมิตสวิตช์ของข้อต่อหนึ่งข้อ (เช่น J1 ที่โคนแขน) ระยะใกล้ ชี้ให้เห็นตัวสวิตช์และชิ้นส่วนที่หมุนมากดสวิตช์ ติดป้าย "ลิมิตสวิตช์ J1" ถ้าทำได้ ถ่ายอีกภาพของ J6 ด้วย
รูป 5.6    arm-calibrate-output.jpg                 [ภาพหน้าจอ] หน้าจอระหว่าง calibrate แขนซ้ายจนจบ
         จับภาพหน้าจอ: Terminal หลังสั่ง arm calibrate left จนจบ ให้เห็นกล่องคำเตือน "=== CALIBRATE แขนซ้าย — ลำดับ: 2 6 5 4 3 1 (ทีละขั้น ...) ===" บรรทัด "── ขั้น 1/6 ──" กับบรรทัดบอกทางที่ข้อจะหมุน บรรทัด "ดูว่าทางที่จะหมุนโล่ง แล้วกด Enter" บรรทัด ✓ J6 เจอสวิตช์แล้ว และ → ข้อ 6 ไป +0.0° บรรทัด "calibrate ครบตามที่สั่งแล้ว" และบรรทัด "เสร็จแล้ว — ..." (ตัดเป็นสองภาพได้ถ้ายาว)
รูป 5.7    arm-start-windows.jpg                    [ภาพหน้าจอ] หน้าต่าง arm start และ arm player ที่เปิดค้างไว้
         จับภาพหน้าจอ: Terminal สองหน้าต่างวางเคียงกัน หน้าต่าง 1 arm start เห็นบรรทัดเช็กค่าชดเชยศูนย์ "... ตรงกับไฟล์ ✓" และ "เปิดระบบแขน (ซ้าย=real @ ... · ขวา=real @ ...)" หน้าต่าง 2 arm player เห็นบรรทัด "เปิดตัวเล่นโปรแกรม speed=0.19 rad/s + ตัวคุมมือ ..." ติดป้าย "หน้าต่าง 1" "หน้าต่าง 2"
รูป 6.1    teach-rviz-joints.jpg                    [ภาพหน้าจอ] RViz กับแผง MotionPlanning: เลือกแขนและเลื่อนมุมข้อต่อ
         จับภาพหน้าจอ: หน้าต่าง RViz เต็มจอบน Pi เห็นโมเดลสองแขน เสา หัว กล้อง และแขนสีส้มโปร่งที่ถูกเลื่อนไว้ต่างจากแขนจริง ไฮไลต์ช่อง Planning Group (เลือก left_arm) และแท็บ Joints ที่มีแถบเลื่อนของแต่ละข้อ ติดป้าย "แขนสีส้ม = ท่าที่จะไป"
รูป 6.2    teach-rviz-plan-execute.jpg              [ภาพหน้าจอ] แท็บ Planning: Velocity Scaling 1.0 ปุ่ม Plan &amp; Execute และปุ่ม Stop
         จับภาพหน้าจอ: แท็บ Planning ของแผง MotionPlanning ระยะใกล้ วงช่อง Velocity Scaling ที่เป็น 1.00 ปุ่ม Plan &amp; Execute และปุ่ม Stop ติดป้ายแต่ละจุด
รูป 6.3    teach-program-timeline.jpg               [แผนผัง] โปรแกรม pick2 เมื่อเล่นจริง: สองแขนเดินไปพร้อมกันทีละขั้น
         วาด: แผนภาพเวลาแนวนอนสองแถว แถวบน "แขนซ้าย" แถวล่าง "แขนขวา" แบ่งเป็น 5 ช่องตามขั้น: 1 rest|rest, 2 act1|act1, 3 act2|แถบจาง "ค้างที่ act1 (-)", 4 กล่อง "wait 1 s" คร่อมสองแถว, 5 rest|rest ระหว่างขั้นวาดเส้นแนวตั้งเขียนว่า "รอทุกแขนถึง" และใส่หมายเหตุใต้ขั้น 3 ว่า "- ไม่ได้กลับ rest"
รูป 6.4    teach-list-output.jpg                    [ภาพหน้าจอ] ผลของ arm list: ท่าของแต่ละแขนและโปรแกรมทั้งหมด
         จับภาพหน้าจอ: Terminal หลังสั่ง arm list เห็นบรรทัดไฟล์ หัวข้อ "ท่าแขนซ้าย (...)" และ "ท่าแขนขวา (...)" พร้อมมุมเป็นองศา และหัวข้อ "โปรแกรม (...)" ที่แสดงขั้นแบบ a/b → c/d ถ้าทำได้ต่อด้วยผล arm show pick2 ด้านล่าง
รูป 6.5    teach-edit-loop.jpg                      [แผนผัง] วงจรแก้ท่า: goto → ปรับใน MoveIt → teach ชื่อเดิม → ลองเล่น
         วาด: วงกลมสี่กล่องต่อกันด้วยลูกศร "arm goto left act1" → "ปรับใน MoveIt (Joints → Plan &amp; Execute)" → "arm teach left act1 (ชื่อเดิม ทับของเดิม)" → "arm run pick2 (ช้าๆ)" แล้ววนกลับกล่องแรก ใส่ข้อความข้างวงว่า "ทุกโปรแกรมที่ใช้ act1 ได้ค่าใหม่ทันที ไม่ต้องรีสตาร์ท"
รูป 6.6    teach-remote-switches.jpg                [รูปถ่าย] สวิตช์บนรีโมท FlySky ที่ใช้สั่งแขน
         ถ่าย: รีโมท FlySky FS-ST8 จากด้านหน้า เห็นสวิตช์ด้านบนทั้งหมด ติดป้ายสวิตช์ที่สั่ง "เล่นโปรแกรม" (ตัวที่ตั้งเป็นช่อง CH6 — SWB หรือ SWC ตามที่ตั้งจริง) "SWD = หยุดแขน" และ "SWA = ARM ล้อ" พร้อมลูกศรบอกทิศ ขึ้น/ลง
รูป 6.7    teach-remote-window.jpg                  [ภาพหน้าจอ] หน้าต่าง arm remote ขณะโยกสวิตช์
         จับภาพหน้าจอ: Terminal ที่เปิด arm remote แล้วโยกสวิตช์จริง ให้เห็นบรรทัด "SWB โยกลง = เล่นโปรแกรม '1' · SWD โยกลง = หยุดแขน" บรรทัด "สวิตช์ SWB=U SWD=U" "สวิตช์ SWB=D SWD=U" "SWB โยกลง -&gt; เล่นโปรแกรม '1'" และ "แขนรายงาน: 1:ok"
รูป 7.1    hand-closeup.jpg                         [รูปถ่าย] AmazingHand on the end of an AR4 arm
         Close-up photo of the hand on the end of the arm, showing all four fingers (index, middle, ring, thumb) and where it attaches to joint 6
รูป 7.2    hand-servo-ids.jpg                       [แผนผัง] Servo IDs for each finger, and the rotations that curl or tilt a finger
         Drawing: the hand seen from the palm side, with IDs 1–8 on each finger's servo pair (index 1-2, middle 3-4, ring 5-6, thumb 7-8) · two small side views: arrows a and b turning in opposite directions = finger curls/extends, arrows a and b turning the same way = finger tilts/spreads
รูป 7.3    hand-board-labels.jpg                    [รูปถ่าย] Waveshare Bus Servo Adapter (A) and the points to know
         Photo: the board from directly above, well lit · labels: power input (6 V), jumper in position B, V–G terminals for measuring voltage, servo connector (D V G), USB port · stick a label on the real board saying which arm it belongs to and its serial number, visible in the photo · take a second photo of a meter measuring across V–G
รูป 7.4    hand-scan-output.jpg                     [ภาพหน้าจอ] arm hand-scan output with both hands ready
         Screenshot: a terminal on the Pi after arm hand-scan with both hand boards plugged in · show the board serial line + "left/right arm hand", the ✓ baud line with ID1–ID8 and voltages, and the safe-voltage summary line at the end · circle one servo's voltage for the explanation
รูป 7.5    hand-builtin-poses.jpg                   [รูปถ่าย] Built-in hand gestures
         Photo: a set of 8 shots in a 4×2 grid, plain background, same angle for all (front of the hand, eye level): rock, paper, scissors, windup, like, point, victory (two-fingers-up moment), nonono (pointing moment) · gesture name under each · take them after calibration is done
รูป 7.6    hand-teach-terminal.jpg                  [ภาพหน้าจอ] The arm hand-teach window while posing
         Screenshot: a terminal on the Pi during arm hand-teach · show the help lines at startup, selecting finger 1, the command +10, the status line "index curl … tilt …", and a successful save · if possible, include one "! finger can't go further" warning line for the explanation
รูป 8.1    tray-marker-on-box.jpg                   [รูปถ่าย] ArUco marker id 1 in the middle of the tray floor, top facing the robot
         Photo: high angle looking down into the tray, showing the whole tray and the marker · add an arrow "toward robot" pointing to the top of the marker · add a 120 mm dimension line on the black square, and circle both handles on the long sides · if the table has tape or a stop marking the tray position, show it too
รูป 8.2    tray-detector-view.jpg                   [ภาพหน้าจอ] arm tray image in Foxglove: marker box, axes and stability numbers
         Image from /tray/image/compressed; top line: OK, frames, spread, position relative to the arm (arm), distance (dist), reproj
รูป 8.3    tray-teach-touches.jpg                   [แผนผัง] Touch poses: move the tray in two directions, same wrist angle every time
         Drawing: top view, the tray in its normal position (solid line) and 4–5 shifted positions (dashed) 3–7 cm apart, both left-right and forward-back, all at the same angle · a red touch point at the same spot on every tray · in one corner, the fingertip/wrist drawn in the same orientation each time, with the text "same wrist angle" and "don't rotate the tray"
รูป 8.4    tray-grip-handle.jpg                     [รูปถ่าย] Real grasp: fingers in tray_grip gripping the handle
         Photo: side view at the height of the tray rim, close enough to see the fingers hooked on the long-side handle · pair it with a shot of tray_grip0 (fingers ready, before gripping) from the same angle · place them side by side with the gesture names
รูป 8.5    tray-pick-sequence.jpg                   [แผนผัง] The five pick steps of arm tray-pick
         Drawing: side view, 5 panels from left to right (1) fingers tray_grip0 (2) wrist to the hover point 8 cm above the grasp (3) straight down, perpendicular to the tray floor (down arrow) (4) fingers tray_grip grip the handle (5) straight up and hold (up arrow, about 9–10 cm) · a small panel at the end shows the put-back r in reverse order
รูป 8.6    tray-pick-plan.jpg                       [ภาพหน้าจอ] The arm tray-pick window after pressing Enter: plan and confirmation prompt
         Screenshot: a terminal on the Pi during arm tray-pick after pressing Enter, showing the plan text and the line "Pick now? Type y then Enter" · if possible, take another shot of a refusal message (e.g. tray moved too far) for the section on why it won't pick
รูป 9.2    base-mega-wiring.jpg                     [รูปถ่าย] Arduino Mega และสายที่ต่อ
         ถ่าย: Mega จากด้านบน เห็นสาย relay (22–29), สายรีโมท (2–9) และสาย encoder (A8–A14) ติดป้ายกลุ่มสาย
รูป 9.3    base-relay-hw687.jpg                     [รูปถ่าย] บอร์ด relay และลูกบิดความเร็ว HW-687 ของแต่ละล้อ
         ถ่าย: บอร์ด relay 8 ช่อง + HW-687 สี่ตัว ติดป้ายว่าลูกบิดไหนคือล้อ FL FR RL RR
รูป 9.4    base-opto-board.jpg                      [รูปถ่าย] บอร์ด opto PC817 ที่แปลงสัญญาณ encoder ให้ Mega
         ถ่าย: บอร์ด opto ใกล้ๆ เห็นขา IN/G ฝั่ง encoder และ V/G ฝั่ง Mega ติดป้ายช่อง 1–4
รูป 9.5    base-wheel-tune-output.jpg               [ภาพหน้าจอ] หน้าจอ wheel-tune ระหว่างจูน
         จับภาพหน้าจอ: arm wheel-tune ที่มีล้อขึ้น ✓ บางล้อ และ เพิ่ม/ลด บางล้อ
รูป 10.1   lidar-mount.jpg                          [รูปถ่าย] lidar บนแผ่นฐานและเสาที่อยู่ข้างหลัง
         ถ่าย: lidar จากด้านข้างและด้านบน เห็นระยะถึงขอบแผ่นหน้า และเสาลำตัวที่อยู่ข้างหลัง
รูป 10.2   lidar-check-bottle.jpg                   [แผนผัง] วางขวดสำหรับ lidar-check
         วาด: ภาพมองจากบน ขวดอยู่หน้าหุ่น 1 m ตรงแนวกลาง (ตลับเมตรจากมุมหน้าซ้าย/ขวาเท่ากัน) และตำแหน่งที่สองข้างซ้ายของหุ่น
รูป 10.3   lidar-foxglove-map.jpg                   [ภาพหน้าจอ] แผนที่ระหว่างทำใน Foxglove
         จับภาพหน้าจอ: Foxglove panel 3D เห็น /map สีเทา จุด /scan และตำแหน่งหุ่น
รูป 11.2   guard-stop-test.jpg                      [รูปถ่าย] ทดสอบกันชน: คนยืนหน้าหุ่น
         ถ่าย: หุ่นหยุดหน้าคน เห็นตลับเมตรวัดระยะจากขอบหน้าฐานถึงหน้าแข้งและปลายเท้า
รูป 12.2   mission-demo-run.jpg                     [รูปถ่าย] ภารกิจ demo_ab ระหว่างฐานวิ่งไป B
         ถ่าย: หุ่นถือกล่องแขนพับ กำลังวิ่งจาก A ไป B เห็นป้าย A และ B บนพื้น
รูป 13.1   rps-setup-overview.jpg                   [รูปถ่าย] Game layout: the robot in the rps_ready pose and the player's position
         Photo: oblique view from the robot's side, showing the left arm in rps_ready with the hand in windup in front of the camera, the Astra camera on the pole, the table in front of the robot, and a player holding a hand out over the table · show the HUD screen too if there is one · labels: camera, ready pose, where the player holds their hand, arm power switch
รูป 13.2   rps-round-flow.jpg                       [แผนผัง] The sequence of one rock-paper-scissors round
         Drawing: loop diagram: rps_ready (windup) → count (J1 up/down 3 times) → shoot (hand throws gesture) → camera reads for 1.2 s → 4-way branch: player wins (victory_pose + like), player loses (lose_pose + nonono), draw (loop back and play again ≤ 2 times), no hand seen (nonono) → hold 3 s, open hand → return via move_readyP1 → move_readyP2 → rps_ready → wait for an index finger ≤ 60 s → next round
รูป 13.3   rps-terminal-windows.jpg                 [ภาพหน้าจอ] The game's three windows: arm start, arm rps and arm rps play
         Screenshot: 3 terminal windows side by side on one screen (title them 1/2/3) · window 3 showing the line "Rock-paper-scissors! ..." and the result line "robot: … · player: … → …" · window 2 showing the log line "up = joint 1 …"
รูป 13.4   rps-player-gestures.jpg                  [รูปถ่าย] Player gestures the camera reads well
         Photo: from the pole camera's viewpoint (or captured from /rps/vision/image/compressed), 4 shots side by side: rock, paper, scissors (index+middle), index finger up (play again) · palm facing the camera, hand over the table · add a fifth shot as a bad example: hand turned sideways (crossed out)
รูป 13.5   rps-foxglove-hud.jpg                     [ภาพหน้าจอ] Foxglove with two panels: the HUD and the camera image reading the hand
         Screenshot: Foxglove on the PC split in two: on the left, Image panel /rps/hud/image/compressed showing YOU WIN! or the 3-2-1 count; on the right, Image panel /rps/vision/image/compressed showing the player's hand · show the topic names in the panel headers and the running score in the HUD's top right
รูป 13.6   rps-show-poses.jpg                       [รูปถ่าย] Show poses: victory_pose with a thumbs-up, and lose_pose with a finger wag
         Photo: a pair of shots from the same angle (front of the robot, slightly oblique, whole left arm visible): left, the arm in victory_pose with hand gesture like · right, the arm in lose_pose with hand gesture nonono (index tilted moment) · pose names under the photos
