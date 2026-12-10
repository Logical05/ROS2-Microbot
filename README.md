# Micro-bot (U-bot)

โครงการ **Micro-bot (U-bot)** เป็นระบบหุ่นยนต์เคลื่อนที่แบบล้อสองข้าง
(Differential Drive) ที่พัฒนาด้วย ROS 2 และจำลองการทำงานร่วมกันเป็นฝูง
หุ่นยนต์แต่ละตัวเคลื่อนที่ไปยังจุดหมาย จากนั้นจองตำแหน่งของตัวเองเป็น
หนึ่งด้านของโครงสร้างสามเหลี่ยม และปรับตำแหน่งร่วมกันเมื่อมีหุ่นยนต์เข้าร่วมเพิ่ม

## ความสามารถ

- จำลองหุ่นยนต์หลายตัวใน Gazebo Sim โดยสุ่มตำแหน่งเริ่มต้นภายในพื้นที่ที่กำหนด
- เคลื่อนที่ด้วยตัวควบคุม Differential Drive และหลบเลี่ยงหุ่นยนต์ที่อยู่ใกล้
- จองตำแหน่งด้านของโครงสร้างผ่าน ROS topic โดยไม่กำหนดตำแหน่งจากหมายเลขหุ่นยนต์
- สร้างแนวต่อเนื่องของสามเหลี่ยม โดยหุ่นยนต์แต่ละตัวทำหน้าที่เป็นหนึ่งด้าน
- จัดตำแหน่งศูนย์กลางของโครงสร้างให้ตรงกับ `goal_position`
- แสดงตำแหน่งหุ่นยนต์ เวกเตอร์แรง ระยะห่าง และตำแหน่ง slot ที่จองใน Pygame

## โครงสร้างแพ็กเกจ

| แพ็กเกจ | หน้าที่ |
| --- | --- |
| `ubot_description` | โมเดล URDF/Xacro, ล้อ และการตั้งค่า ros2_control |
| `ubot_control` | ตัวควบคุมหุ่นยนต์ การตรวจจับเพื่อนบ้าน รูปทรง lattice และระบบจอง slot |
| `ubot_interfaces` | ข้อความ ROS ที่ใช้รายงานแรงและการจองตำแหน่ง |
| `ubot_bringup` | launch files และไฟล์พารามิเตอร์สำหรับเริ่มระบบ |
| `ubot_monitor` | รับข้อมูลฝูงหุ่นยนต์และแสดงผลด้วย Pygame |

## สิ่งที่ต้องมี

- Ubuntu ที่ติดตั้ง ROS 2 Jazzy
- `colcon` และ `rosdep`
- Gazebo Sim พร้อม ROS-Gazebo integration
- ROS 2 packages สำหรับ `ros2_control`, `diff_drive_controller`,
  `robot_state_publisher` และ `rviz2`
- Python packages `pygame`, `numpy` และ `tf_transformations`

ติดตั้ง dependencies ที่ประกาศในแพ็กเกจด้วย `rosdep`:

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

หากระบบยังไม่มี Pygame ให้ติดตั้งแพ็กเกจ Pygame สำหรับ Python เพิ่มเติม
ผ่าน package manager ของระบบ

## Build

รันจากโฟลเดอร์รากของ workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## เริ่มจำลองฝูงหุ่นยนต์

```bash
ros2 launch ubot_bringup swarm_simulation.launch.py
```

ค่าเริ่มต้นจะเปิดโลก Gazebo ว่าง สร้างหุ่นยนต์ 4 ตัว และเริ่ม Pygame monitor
พร้อมกัน สามารถกำหนดจำนวนหุ่นยนต์และพื้นที่เริ่มต้นได้ เช่น:

```bash
ros2 launch ubot_bringup swarm_simulation.launch.py \
  num_robots:=6 \
  spawn_radius:=5.0 \
  min_distance:=1.5 \
  random_orientation:=true
```

อาร์กิวเมนต์ของ launch:

| อาร์กิวเมนต์ | ค่าเริ่มต้น | ความหมาย |
| --- | ---: | --- |
| `num_robots` | `4` | จำนวนหุ่นยนต์ที่จะสร้าง (อย่างน้อย 1) |
| `spawn_radius` | `5.0` | รัศมีพื้นที่สุ่มตำแหน่งเริ่มต้น หน่วยเมตร |
| `min_distance` | `1.5` | ระยะห่างขั้นต่ำระหว่างตำแหน่งเริ่มต้น หน่วยเมตร |
| `random_orientation` | `true` | สุ่มทิศทางเริ่มต้นของหุ่นยนต์ |

### กำหนดจุดหมาย

หลังเริ่ม simulation ให้ส่งพิกัดศูนย์กลางเป้าหมายบน topic
`/swarm/goal_position` ชนิด `geometry_msgs/msg/Point`:

```bash
ros2 topic pub --once /swarm/goal_position geometry_msgs/msg/Point \
  "{x: 2.0, y: 1.0, z: 0.0}"
```

พิกัด `x` และ `y` เป็นตำแหน่งศูนย์กลางของโครงสร้างในหน่วยเมตร ส่วน `z`
ไม่ได้ใช้ควบคุมการเคลื่อนที่บนระนาบ

## การจองตำแหน่งและการสร้างโครงสร้าง

เมื่อหุ่นยนต์เข้าใกล้จุดหมายภายใน `slot_claim_radius` จะจอง slot ว่าง
และเผยแพร่ข้อมูลผ่าน `/swarm/slot_reservations` โดยข้อความ
`ubot_interfaces/msg/SlotReservation` ประกอบด้วย:

- `robot_id`: หมายเลขหุ่นยนต์สำหรับระบุตัวตน
- `slot_index`: หมายเลข slot เริ่มจาก 0
- `goal_x`, `goal_y`: พิกัดศูนย์กลางเป้าหมาย
- `yaw`: ทิศทางที่ใช้กำหนดแนวของโครงสร้าง
- `request_time_ns`: เวลาที่ส่งคำขอจอง

การจองถูกเผยแพร่ซ้ำเป็น heartbeat เพื่อให้หุ่นยนต์อื่นรับรู้สถานะล่าสุด
และปล่อยการจองของหุ่นยนต์ที่ขาดการติดต่อเกิน `reservation_lease_seconds`
ถ้ามีคำขอจอง slot เดียวกัน ระบบใช้เวลาคำขอและ `robot_id` เป็นเกณฑ์
ในการจัดการการชนกันของการจอง

เป้าหมายของแต่ละ slot คำนวณจากรูปทรง lattice และจำนวนการจองที่ยังใช้งานอยู่
เมื่อมีหุ่นยนต์เข้าร่วม โครงสร้างจะปรับตำแหน่ง slot ใหม่โดยคง centroid
ไว้ที่จุด `goal_position` ถ้ามีหุ่นยนต์อยู่ 3 ตัว หุ่นยนต์ทั้ง 3 ตัวแรกจะสร้างสามเหลี่ยม โดยส่วนหุ่นยนต์ที่เพิ่มเข้ามา
จะต่อด้านของสามเหลี่ยมชุดถัดไป

## Pygame Monitor

หน้าต่าง Pygame แสดงตำแหน่งและทิศทางหุ่นยนต์ ระยะห่างระหว่างหุ่นยนต์
เวกเตอร์แรง และข้อมูลสถิติ วงกลมสีฟ้าอมเขียวพร้อมป้าย `R<robot_id> S<slot_index>`
แสดงตำแหน่งกึ่งกลางของด้านที่แต่ละหุ่นยนต์จองไว้บนแผนที่

ใช้ล้อเมาส์หรือปุ่ม Page Up / Page Down เพื่อเลื่อนแผงข้อมูลด้านขวา

## ROS topics ที่ใช้

| Topic | ชนิดข้อความ | ใช้งาน |
| --- | --- | --- |
| `/swarm/goal_position` | `geometry_msgs/msg/Point` | จุดหมายและ centroid ของโครงสร้าง |
| `/swarm/gz_odom_ground_truth` | `nav_msgs/msg/Odometry` | สถานะตำแหน่งจาก Gazebo |
| `/swarm/slot_reservations` | `ubot_interfaces/msg/SlotReservation` | สื่อสารการจอง slot |
| `/swarm/monitor_info` | `ubot_interfaces/msg/Monitor` | รายงานเวกเตอร์แรงของหุ่นยนต์ |
| `/ubotN/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | คำสั่งความเร็วของหุ่นยนต์แต่ละตัว |

ตรวจสอบ topic ที่กำลังทำงานได้ด้วย:

```bash
ros2 topic list
ros2 topic echo /swarm/slot_reservations
```

## พารามิเตอร์หลัก

ค่าตั้งต้นอยู่ใน [`src/ubot_bringup/config/parameters.yaml`](src/ubot_bringup/config/parameters.yaml)
โดยแต่ละหุ่นยนต์รับพารามิเตอร์เดียวกันจาก launch:

| พารามิเตอร์ | ค่าเริ่มต้น | ความหมาย |
| --- | ---: | --- |
| `detected_radius` | `1.0` | รัศมีตรวจจับหุ่นยนต์เพื่อนบ้าน หน่วยเมตร |
| `slot_claim_radius` | `1.0` | ระยะจากจุดหมายที่เริ่มจอง slot หน่วยเมตร |
| `reservation_lease_seconds` | `5.0` | เวลาก่อนลบการจองของหุ่นยนต์ที่ไม่ส่ง heartbeat |
| `influence_distance` | `0.5` | ระยะที่แรงผลักจากหุ่นยนต์เพื่อนบ้านเริ่มทำงาน |
| `min_separation_distance` | `0.35` | ระยะต่ำสุดที่ใช้คำนวณแรงผลัก |
| `attractive_gain` | `1.0` | อัตราขยายแรงดึงเข้าหาเป้าหมาย |
| `repulsive_gain` | `0.5` | อัตราขยายแรงผลักจากเพื่อนบ้าน |
| `max_repulsive_force` | `5.0` | ขนาดแรงผลักสูงสุด |
| `max_linear_velocity` | `0.3` | ความเร็วเชิงเส้นสูงสุด หน่วยเมตร/วินาที |
| `max_angular_velocity` | `1.5` | ความเร็วเชิงมุมสูงสุด หน่วยเรเดียน/วินาที |
| `angular_gain` | `2.0` | อัตราขยายการแก้ทิศทาง |
| `position_tolerance` | `0.01` | ค่าคลาดเคลื่อนตำแหน่งที่ยอมรับ หน่วยเมตร |
| `yaw_tolerance` | `0.05` | ค่าคลาดเคลื่อนทิศทางที่ยอมรับ หน่วยเรเดียน |
| `lattice_edge_length` | `1.2` | ความยาวด้านของ lattice หน่วยเมตร |
| `lattice_yaw` | `0.0` | มุมหมุนตั้งต้นของโครงสร้าง หน่วยเรเดียน |