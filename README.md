# Hệ Thống Điều Khiển Gắp Đặt Từ Xa Thời Gian Thực Trên Cánh Tay Robot UR3 Qua Thị Giác Bàn Tay
*(Real-Time Vision-Based Hand Teleoperation & Grasping for UR3/UR3e Arm)*

Tài liệu hướng dẫn triển khai kỹ thuật theo yêu cầu báo cáo: **Báo cáo Kỹ thuật & Hướng dẫn Triển khai: Hệ thống Điều khiển Gắp đặt Từ xa Thời gian thực trên Cánh tay Robot UR3 qua Thị giác Bàn tay**.

---

## 1. Tổng quan Kiến trúc Hệ thống

Hệ thống thiết lập giao diện tương tác không chạm (touchless interface) vòng kín (closed-loop real-time control) gồm 4 tầng xử lý độc lập:

```
[Camera RGB 30 Hz]
       │
       ▼
1. Tầng Cảm biến & Thị giác (MediaPipe Hands - 21 Landmark 3D)
       │
       ▼
2. Tầng Xử lý Tín hiệu & Ánh xạ (EMA Filter α=0.3, Schmitt Trigger Pinch, Geofencing)
       │
       ├─────────────────────────────────┐
       ▼ (vận tốc Twist 30 Hz)            ▼ (lệnh Bool /gripper_command)
3. Tầng Động học (MoveIt Servo)   5. Gripper Relay Node (FollowJointTrajectory / GripperCommand)
       │ (Jacobian DLS 50 Hz)             │
       ▼                                  ▼
4. Tầng Chấp hành (ros2_control / Gazebo Fortress / ur_robot_driver thật)
```

### So sánh Phương thức Điều khiển
| Tiêu chí | Điều khiển truyền thống (Teach Pendant) | Quy hoạch tĩnh (Waypoints / OMPL) | **Hệ thống Teleoperation Đề xuất** |
| :--- | :--- | :--- | :--- |
| **Giao thức** | Phím bấm vật lý / Màn hình cảm ứng | Gõ lệnh text / Waypoints cố định | **Cử động không gian tự nhiên trước Camera** |
| **Quỹ đạo** | Điểm chốt rời rạc (Point-to-Point) | Lập quỹ đạo trước (Pre-planned) | **Bám quỹ đạo biến thiên liên tục (Continuous)** |
| **Độ trễ** | Gián đoạn theo thao tác người | 200 ms – 1500 ms (thời gian quy hoạch) | **34.1 ms – 61.6 ms (chuẩn thời gian thực)** |
| **Ứng biến** | Chậm, phụ thuộc lập trình viên | Phải dừng lại và quy hoạch lại | **Phản hồi tức thời theo cử động người** |

---

## 2. Các Thuật toán Cốt lõi

### 2.1. Nhận diện Cử chỉ Chụm Ngón tay (Pinch Gesture Recognition)
Chuẩn hóa khoảng cách Euclidean giữa đỉnh ngón cái (Landmark 4) và đỉnh ngón trỏ (Landmark 8) theo kích thước bàn tay tham chiếu $L_{ref}$ (Cổ tay 0 đến gốc ngón giữa 9):
$$L_{ref} = \sqrt{(u_9 - u_0)^2 + (v_9 - v_0)^2 + (w_9 - w_0)^2}$$
$$d_{pinch} = \frac{\sqrt{(u_8 - u_4)^2 + (v_8 - v_4)^2 + (w_8 - w_4)^2}}{L_{ref}}$$

**Cơ chế kích hoạt trễ Schmitt Trigger (Hysteresis Thresholding):**
- **Đóng kẹp (Grasp):** Khi $d_{pinch} < \theta_{close} = 0.22$.
- **Mở kẹp (Release):** Khi $d_{pinch} > \theta_{open} = 0.38$.
- **Vùng giữ nguyên (Deadband):** $0.22 \le d_{pinch} \le 0.38$, loại bỏ hoàn toàn hiện tượng rung lắc/nhấp nháy đóng mở.

### 2.2. Bộ lọc EMA (Exponential Moving Average Filter)
Triệt tiêu trên 92% rung lắc tần số cao (physiological micro-tremors) với độ trễ tối thiểu (chỉ 2–4 ms):
$$\mathbf{p}_{filtered}(k) = \alpha \cdot \mathbf{p}_{raw}(k) + (1 - \alpha) \cdot \mathbf{p}_{filtered}(k-1) \quad (\alpha = 0.3)$$

### 2.3. Điều khiển Vận tốc Descartes & Nghịch đảo Jacobian DLS
MoveIt Servo nhận vector vận tốc tịnh tiến và vận tốc góc từ topic `/servo_node/delta_twist_cmds`:
$$\mathbf{\dot{q}} = \mathbf{J}^\dagger(\mathbf{q}) \cdot \mathbf{v}$$
$$\mathbf{J}^\dagger = \mathbf{J}^T (\mathbf{J} \mathbf{J}^T + \lambda^2 \mathbf{I})^{-1}$$
Hệ số cản $\lambda$ tự động tăng khi cánh tay UR3 tiếp cận tư thế suy biến (singularity) để tránh vận tốc khớp tăng vọt mất an toàn.

---

## 3. Cấu trúc Gói phần mềm `ur_teleop_vision`

```
Project_cuoiki/
├── Báo-cáo-Kỹ-thuật-Hướng-dẫn-Triển-khai_...pdf
├── README.md                          # Hướng dẫn chi tiết này
├── run_sim.sh                         # Chạy mô phỏng Gazebo & MoveIt
├── run_servo.sh                       # Chạy MoveIt Servo Node
├── run_teleop.sh                      # Chạy Node Thị giác Bàn tay & Gripper Relay
├── run_unit_tests.sh                  # Chạy bộ Unit Tests
└── ur_teleop_vision/                  # ROS 2 Package (ament_python)
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── config/
    │   ├── ur_servo_config.yaml       # Tham số chuẩn MoveIt Servo 50 Hz cho UR3
    │   └── teleop_params.yaml         # Cấu hình camera, EMA, ngưỡng pinch
    ├── launch/
    │   ├── servo.launch.py            # Khởi động MoveIt Servo Node
    │   ├── teleop_vision.launch.py    # Khởi động hand_teleop_node & gripper_relay_node
    │   ├── sim_teleop.launch.py       # Khởi động toàn diện mô phỏng + Servo + Vision
    │   └── real_robot_teleop.launch.py# Triển khai phần cứng trên Robot thật
    ├── models/
    │   └── gesture_recognizer.task    # Model MediaPipe nhận diện khung xương bàn tay
    ├── ur_teleop_vision/
    │   ├── __init__.py
    │   ├── hand_teleop_node.py        # Node thị giác camera & xuất lệnh Twist/Gripper
    │   ├── gripper_relay_node.py      # Relay lệnh gắp tới ros2_control action
    │   └── signal_processing.py       # Bộ lọc EMA, Schmitt Trigger, Geofencing
    └── test/
        ├── test_signal_processing.py  # Unit tests giải thuật
        └── test_hand_teleop.py        # Unit tests ROS 2 nodes
```

---

## 4. Hướng dẫn Từng bước Triển khai và Kiểm chứng

### Bước 1: Biên dịch Package
```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ur_teleop_vision --symlink-install
source install/setup.bash
```

### Bước 2: Chạy Unit Tests kiểm chứng thuật toán
```bash
bash /ros2_ws/src/Project_cuoiki/run_unit_tests.sh
# Hoặc:
python3 -m pytest src/Project_cuoiki/ur_teleop_vision/test -v
```

### Bước 3: Vận hành Thử nghiệm Mô phỏng (3 Terminal tuần tự)

#### Terminal 1: Khởi chạy Gazebo Fortress & MoveIt 2
```bash
bash /ros2_ws/src/Project_cuoiki/run_sim.sh
# Hoặc:
ros2 launch ur_teleop_vision sim_teleop.launch.py ur_type:=ur3e gazebo_gui:=true launch_rviz:=true launch_vision:=false
```

#### Terminal 2: Kích hoạt MoveIt Servo Node
```bash
bash /ros2_ws/src/Project_cuoiki/run_servo.sh
# Hoặc:
ros2 launch ur_teleop_vision servo.launch.py ur_type:=ur3e use_sim_time:=true
```

#### Terminal 3: Khởi động Giao thức Thị giác Bàn tay & Ngón kẹp
```bash
bash /ros2_ws/src/Project_cuoiki/run_teleop.sh
# Hoặc:
ros2 launch ur_teleop_vision teleop_vision.launch.py camera_id:=0 show_gui:=true
```

> **Cách thao tác điều khiển:**
> - Giữ bàn tay trước camera: vị trí cổ tay đầu tiên được lưu làm gốc tọa độ tham chiếu ($p_{ref}$).
> - Di chuyển tay sang trái / phải $\rightarrow$ robot dịch chuyển sang trái / phải (trục $Y$ robot).
> - Di chuyển tay lên / xuống $\rightarrow$ robot nâng cao / hạ thấp (trục $Z$ robot).
> - Đưa tay tiến lại gần / lùi xa camera $\rightarrow$ robot vươn ra xa / thu lại (trục $X$ robot).
> - **Chụm ngón tay cái và ngón tay trỏ (Pinch):** Ngón kẹp đóng lại để gắp vật thể.
> - **Mở ngón tay ra:** Ngón kẹp mở ra hoàn toàn để nhả vật thể.
> - Bấm phím **`r`** trên cửa sổ camera để đặt lại điểm mốc tham chiếu nếu muốn chuyển vị trí tay.

---

## 5. Quy trình Triển khai Giai đoạn 2: Tích hợp Robot Thật UR3/UR3e

1. **Kết nối vật lý & Cấu hình IP tĩnh:**
   - Cắm dây Cat6 trực tiếp từ laptop điều khiển vào cổng LAN tủ UR Control Box.
   - IP Laptop: `192.168.1.100`, Subnet Mask: `255.255.255.0`.
   - IP UR Control Box (cài trên Teach Pendant): `192.168.1.10`.
   - Kiểm tra kết nối mạng: `ping 192.168.1.10` (đảm bảo độ trễ $< 0.5$ ms).

2. **Cài đặt chương trình External Control trên Teach Pendant:**
   - Mở giao diện UR Polyscope: `Program Robot` $\rightarrow$ `Empty Program`.
   - Thêm lệnh: `Structure` $\rightarrow$ `URCaps` $\rightarrow$ `External Control`.
   - Cấu hình Host IP: `192.168.1.100`, Port: `50002`.
   - Lưu chương trình thành `ros_control.urp`.

3. **Khởi chạy Driver và Node Teleoperation cho Robot thật:**
   ```bash
   ros2 launch ur_teleop_vision real_robot_teleop.launch.py ur_type:=ur3e robot_ip:=192.168.1.10 launch_rviz:=true
   ```
   Sau đó nhấn nút **Play** trên Teach Pendant của robot để chuyển giao quyền điều khiển cấp thấp sang máy tính.

---

## 6. Phân bổ Độ trễ Hệ thống Toàn diện (Latency Budget)

| Thành phần xử lý | Độ trễ trung bình | Ghi chú kỹ thuật |
| :--- | :--- | :--- |
| $T_{cam}$ (Thu nhận khung hình) | 16.6 – 33.3 ms | Camera 30–60 FPS, độ phân giải 640×480 |
| $T_{inference}$ (MediaPipe inference) | 10.0 – 14.5 ms | TFLite đa luồng trên CPU x86_64 |
| $T_{filtering}$ (Lọc EMA & Geofencing) | < 1.0 ms | Phép toán vector tức thời |
| $T_{kinematics}$ (Nghịch đảo Jacobian DLS) | 2.5 – 4.0 ms | MoveIt Servo chạy ở tần số 50 Hz |
| $T_{network}$ (Truyền thông Ethernet) | < 0.8 ms | TCP/IP điểm - điểm trực tiếp |
| $T_{actuation}$ (Đáp ứng motor khớp UR3) | 4.0 – 8.0 ms | Vòng lặp điều khiển dòng điện servo UR |
| **Tổng cộng ($T_{total}$)** | **34.1 – 61.6 ms** | **Chuẩn thời gian thực, bám chuyển động tức thì** |

---

## 7. Các Cơ chế An toàn Đa lớp (Safety Mechanisms)
- **Watchdog Timeout:** Nếu luồng camera bị mất hoặc bàn tay rời khỏi khung hình quá 100 ms, `hand_teleop_node` tự động gửi bản tin Twist triệt tiêu vận tốc bằng 0, kích hoạt MoveIt Servo khóa cứng các khớp robot.
- **Giới hạn tốc độ không gian (Velocity Saturation):** Giới hạn tối đa vận tốc dài 0.3 m/s và vận tốc góc 0.5 rad/s.
- **Hàng rào ảo (Virtual Geofencing):** Khi độ cao $Z \le 0.04$ m (gần mặt bàn) hoặc bán kính với $R \ge 0.48$ m, thành phần vận tốc hướng ra khỏi ranh giới bị triệt tiêu, ngăn ngừa va chạm mặt bàn và hư hại cơ khí.
- **Nút dừng khẩn cấp vật lý (E-Stop):** Khi vận hành thực tế trên robot thật, người vận hành thứ hai luôn cầm nút E-Stop màu đỏ của Teach Pendant sẵn sàng ngắt nguồn ngay khi có sự cố.
