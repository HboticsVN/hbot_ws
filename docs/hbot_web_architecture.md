# Tài liệu Thiết kế Hệ thống `hbot_web` (v2.0 — C++17 Architecture)

Tài liệu này mô tả kiến trúc, giao thức truyền thông, cơ chế an toàn điều khiển, thiết kế giao diện đa trang và quy trình biên dịch/triển khai cho package [hbot_web](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web).

---

## 1. Bối cảnh & Mục tiêu thiết kế

Phiên bản `hbot_web` v1.0 sử dụng Python (`rclpy` + Flask-SocketIO) bộc lộ các hạn chế khi vận hành thực tế trên Raspberry Pi:
- Tốn CPU và băng thông do serialize hàng chục nghìn điểm `/map` và `/scan` thành JSON bằng Python (dưới GIL).
- Phụ thuộc CDN ngoài (`socket.io`, FontAwesome, Google Fonts), gây mất kết nối khi điện thoại kết nối trực tiếp vào Wi-Fi Hotspot (`hbot_ap`, không có internet).
- Gọi `nmcli` đồng bộ nhiều lần/giây làm chặn luồng xử lý và tồn tại rủi ro `shell=True`.
- Chưa có trang điều khiển gọn nhẹ chuyên cho màn hình cảm ứng điện thoại và chưa có trang chẩn đoán đầu vào cảm biến (`/scan`, `/imu`, `/odom`, TF2).

**Mục tiêu kiến trúc v2.0:**
1. **Hiệu năng sát phần cứng**: Viết lại toàn bộ backend thành **1 binary C++17 duy nhất** (`rclcpp` + `Boost.Beast`/`Boost.Asio` + `libsqlite3` + `nlohmann/json`), không còn GIL, không `psutil`, không `rosbridge_suite`.
2. **Hoạt động 100% Offline**: Chuyển từ Socket.IO sang **Native WebSocket (`ws://`)**, loại bỏ hoàn toàn CDN; sử dụng **Binary Frames** cho `/map` và `/scan`.
3. **Phân tách 4 giao diện chuyên biệt** theo đúng nhu cầu vận hành:
   - `/` — Map & Navigation (Map 2D, Nav2 Goal/Pose Estimate, SLAM/Nav workflow, SQLite maps).
   - `/manual` — Điều khiển thuần manual cho điện thoại (Single Stick + Dual Stick RC multi-touch, nhẹ tối đa).
   - `/diagnostics` — Kiểm tra thời gian thực toàn bộ cảm biến & sức khỏe hệ thống (chế độ Lite burst probe + nút bật Live Details & Radar).
   - `/config` (alias `/setup`) — Cấu hình Wi-Fi (STA/AP Hotspot, quét mạng, kết nối mạng mới/ẩn, quản lý mạng đã lưu) & thông tin mạng.
4. **Cơ chế an toàn Teleop chống rớt mạng**: Giữ lệnh mượt khi giữ yên joystick, tự động dừng ở backend trong **≤ 300ms** nếu mất kết nối/heartbeat, hiển thị cảnh báo độ trễ **RTT > 150ms**.
5. **Tương thích kép ROS 2 Humble & Jazzy**: Cùng một bộ mã nguồn C++17 biên dịch sạch trên cả **Ubuntu 22.04 / ROS 2 Humble** (Pi hiện tại) lẫn **Ubuntu 24.04 / ROS 2 Jazzy**, giữ nguyên toàn bộ ROS parameters & tên node để chạy thẳng với [base_bringup.launch.py](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_bringup/launch/base_bringup.launch.py).

---

## 2. Kiến trúc tổng thể

```mermaid
flowchart LR
    subgraph Clients["Trình duyệt (Offline-first, Native WS)"]
        P1["/ (Dashboard: Map, Nav, Wi-Fi)"]
        P2["/manual (Mobile 1-Stick / 2-Stick RC)"]
        P3["/diagnostics (Sensors, TF, Pi Health)"]
    end

    subgraph WebNode["hbot_web_node (Single C++17 Binary)"]
        HTTP["WsServer\n(Boost.Beast HTTP + Async WS)"]
        WD["TeleopWatchdog\n(Lease + 300ms Deadman + E-Stop)"]
        DIAG["DiagnosticsTracker\n(Rolling Hz, Age, IMU/Scan/Odom/TF)"]
        SYS["SysMetrics\n(/proc, /sys, getifaddrs)"]
        WIFI["WifiManager\n(Async Worker, fork+execvp nmcli)"]
        MAP["MapStore (libsqlite3)\n& LaunchManager (setsid)"]
        ROS["WebNode (rclcpp::Node)\nMultiThreadedExecutor"]
    end

    subgraph Robot["ROS 2 Robot Stack"]
        SMOOTH["teleop_velocity_smoother"]
        MUX["twist_mux (teleop:100 vs nav:10)"]
        DRV["hbot_driver (watchdog 0.5s)"]
        SENS["/scan, /imu, /odom, /odom_wheel\n/battery/*, /map, /plan, /tf"]
        NAV["Cartographer SLAM / Nav2 Stack"]
    end

    P1 <-->|WS JSON + Binary| HTTP
    P2 <-->|WS JSON (basic+teleop)| HTTP
    P3 <-->|WS JSON + Binary /scan| HTTP

    HTTP <--> WD
    HTTP <--> DIAG
    HTTP <--> WIFI
    HTTP <--> MAP

    WD -->|cmd_vel_teleop 20Hz| ROS
    ROS -->|cmd_vel_teleop| SMOOTH
    SMOOTH -->|cmd_vel_teleop_smoothed| MUX
    NAV -->|cmd_vel_nav_smoothed| MUX
    MUX -->|cmd_vel| DRV
    SENS --> ROS
    ROS --> DIAG
    ROS --> HTTP
    ROS -->|/initialpose, /goal_pose| NAV
    MAP -.->|start_mapping/navigation.sh| NAV
```

### Mô hình luồng & Lazy Subscriptions (Tối ưu CPU Raspberry Pi)
- **ROS 2 SingleThreadedExecutor (1 thread)**: giảm tối đa context-switch và tranh chấp lock `wait_set` trên ARM64.
- **Lazy ROS Subscriptions (Subscribe-on-Demand)**: `syncRosSubscriptions()` chỉ khởi tạo subscription và `tf2_ros::TransformListener` khi có client WebSocket đăng ký kênh tương ứng, và hủy ngay (`.reset()`) khi client đóng trang:
  - **Idle (0 client)**: hủy toàn bộ subscription cảm biến (`/imu`, `/scan`, `/odom`, `/map`, `/tf`, `/cmd_vel*`), tắt polling `nmcli` và lazy timers → **0.x% CPU**.
  - **`/manual`**: chỉ mở `/odom`, `/battery/*` (không `/imu`, không `/scan`, không `/map`, không TF, không `sys_timer_`, không polling `nmcli`).
  - **`/`**: mở `/odom`, `/battery/*`, `/scan`, `/map`, `/amcl_pose`, `/plan`, TF2 (`spin_thread=false`, dùng chung executor).
  - **`/diagnostics` — Chế độ Lite (mặc định)**: chỉ dùng **Burst `GenericSubscription` Probe** (0 deserialization, mở `0.5s` mỗi `3.0s` — duty cycle ~16.7%) để đo trạng thái sống/chết & `Hz` cho `/imu`, `/scan`, `/odom_wheel`, `/cmd_vel*`, đẩy snapshot ở 2Hz.
  - **`/diagnostics` — Chế độ Live Details (tùy chọn bật bằng nút)**: mới mở subscription đầy đủ `/imu` (200Hz), `/scan` + binary mini radar 2D, `/odom_wheel`, `/cmd_vel*` ở 5Hz.
- **Đóng WebSocket tức thì khi chuyển trang**: `ws_client.js` đóng socket ngay trong `pagehide`/`beforeunload` (chống mobile bfcache), kết hợp Boost.Beast `idle_timeout = 6s` + `keep_alive_pings = true` để hủy subscription nặng ngay lập tức khi rời `/diagnostics`.
- **Boost.Asio I/O Thread (1 thread)**: phục vụ HTTP tĩnh và toàn bộ phiên WebSocket bất đồng bộ (hàng đợi gửi giới hạn 32 frames có cơ chế tự bỏ binary frame khi mạng nghẽn).
- **Wi-Fi Polling Thread (1 thread)**: đọc cường độ sóng trực tiếp từ `/proc/net/wireless` (0 subprocess), chỉ gọi `nmcli` kiểm tra SSID/mode mỗi 15 giây khi có client web đang mở.
- **On-Demand Worker Threads**: các tác vụ chậm (`wifi_scan`, `wifi_connect`, `save_map`, `switch_mode`) chạy trên luồng nền riêng.

---

## 3. Giao thức truyền thông WebSocket (`/ws`)

### 3.1. Lọc kênh theo trang (Channel Subscription)
Ngay khi kết nối `ws://<host>:<port>/ws`, client gửi danh sách kênh cần nhận để server chỉ serialize và đẩy đúng dữ liệu cần thiết:

```json
{ "type": "subscribe", "channels": ["basic", "teleop"] }
```

| Kênh | Bitmask | Dữ liệu server gửi | Trang sử dụng |
| :--- | :---: | :--- | :--- |
| `basic` | `1 << 0` | `battery_status`, `odom_status` (≤15Hz), `estop_status`, `mode_status`, `system_status` | `/`, `/manual`, `/diagnostics` |
| `teleop` | `1 << 1` | `teleop_timeout`, `teleop_rejected`, `pong` | `/`, `/manual` |
| `map` | `1 << 2` | Binary `/map` (`0x01`), Binary `/scan` (`0x02`), `map_pose_status`, `amcl_pose_status`, `plan_status` | `/` |
| `diagnostics` | `1 << 3` | `diagnostics_snapshot` (tổng hợp 10Hz) | `/diagnostics` |
| `scan_bin` | `1 << 4` | Binary `/scan` (`0x02`, giới hạn 10Hz cho mini radar) | `/diagnostics` |
| `wifi` | `1 << 5` | Phản hồi thao tác Wi-Fi (`nmcli`) | `/` |
| `system` | `1 << 6` | `system_status` (1Hz: CPU, RAM, Disk, Temp, IP, Wi-Fi) | `/` |

> Khi điện thoại mở `/manual`, server **không gửi** bất kỳ frame `/map`, `/scan`, `/imu`, `/plan` hay TF nào — tiết kiệm tối đa CPU Raspberry Pi và băng thông Wi-Fi.

### 3.2. Định dạng Binary Frame (Little-Endian)

1. **OccupancyGrid (`/map`) — Magic `0x01`** (Header 28 bytes + `width * height` bytes):
   | Offset | Kiểu | Mô tả |
   | :--- | :--- | :--- |
   | `0` | `uint8` | `0x01` (`BIN_MAGIC_MAP`) |
   | `1..3` | `uint8[3]` | Padding `0` |
   | `4` | `uint32` | `width` (cells) |
   | `8` | `uint32` | `height` (cells) |
   | `12` | `float32` | `resolution` (m/cell) |
   | `16` | `float32` | `origin_x` (m) |
   | `20` | `float32` | `origin_y` (m) |
   | `24` | `float32` | `origin_yaw` (rad) |
   | `28..` | `int8[]` | Dữ liệu lưới thô (`-1`, `0..100`) — đọc trực tiếp bằng `Int8Array` trên JS |

2. **LaserScan (`/scan`) — Magic `0x02`** (Header 24 bytes + `count * 4` bytes):
   | Offset | Kiểu | Mô tả |
   | :--- | :--- | :--- |
   | `0` | `uint8` | `0x02` (`BIN_MAGIC_SCAN`) |
   | `1..3` | `uint8[3]` | Padding `0` |
   | `4` | `float32` | `angle_min` (rad) |
   | `8` | `float32` | `angle_increment` (rad) |
   | `12` | `float32` | `range_min` (m) |
   | `16` | `float32` | `range_max` (m) |
   | `20` | `uint32` | `count` (số tia) |
   | `24..` | `float32[]` | Mảng khoảng cách (`NaN`/`Inf`/ngoài tầm được chuẩn hóa về `0.0f`) — đọc bằng `Float32Array` |

---

## 4. Cơ chế An toàn Teleop (Lease + Heartbeat + 300ms Deadman Watchdog)

Thay vì chỉ gửi lệnh khi ngón tay di chuyển (gây dừng giữa chừng khi giữ tay) hoặc giữ lệnh vô hạn (nguy hiểm khi rớt Wi-Fi), `TeleopWatchdog` ([teleop_watchdog.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/teleop_watchdog.hpp)) áp dụng mô hình **Lease + Heartbeat + Watchdog đa tầng**:

```mermaid
sequenceDiagram
    participant Client as Mobile / Web Client
    participant WD as TeleopWatchdog (C++ 20Hz)
    participant ROS as cmd_vel_teleop -> twist_mux -> hbot_driver

    Client->>WD: {"type":"teleop", "x":0.2, "z":0.0, "t":...}
    WD-->>Client: {"type":"pong", "t":..., "accepted":true} (tính RTT)
    loop Mỗi 50ms (20Hz)
        WD->>ROS: Twist(0.2, 0.0)
    end
    loop Mỗi 100ms khi giữ joystick != 0
        Client->>WD: {"type":"hb", "t":...}
        WD-->>Client: {"type":"pong", "t":...} (cảnh báo nếu RTT > 150ms)
    end

    alt Nhả joystick về 0 hoặc ẩn tab/khóa màn hình
        Client->>WD: {"type":"teleop_stop"}
        WD->>ROS: 4 nhịp Twist(0, 0) (200ms) rồi ngừng publish
    else Mất Wi-Fi / treo app / đóng socket
        Note over WD: Quá 300ms không nhận hb/teleop HOẶC ws_close
        WD->>ROS: Twist(0, 0) ngay lập tức -> nhả lease -> gửi teleop_timeout
    end
```

**Các lớp bảo vệ nối tiếp (Defense in Depth):**
1. **Lớp trình duyệt**: Chặn khi `visibilitychange` (khóa màn hình / chuyển app), `window.blur`, `pagehide`, `pointercancel` → gửi `teleop_stop` ngay. Đo RTT liên tục và hiện banner cảnh báo khi `RTT > 150ms`.
2. **Lớp Backend `TeleopWatchdog`**:
   - **Single-Owner Lease**: Tại một thời điểm chỉ 1 client được cầm lái; client khác bị từ chối cho tới khi người đang lái nhả tay hoặc hết hạn 300ms.
   - **Deadman Timeout (`300ms`)**: Tự cắt về `(0, 0)` nếu mất heartbeat quá `300ms` hoặc socket đóng.
   - **Braking Burst**: Khi dừng, phát 4 nhịp `Twist(0, 0)` (200ms) để `teleop_velocity_smoother` hãm êm rồi ngừng phát hoàn toàn để `twist_mux` trả quyền lại cho Nav2.
   - **E-Stop toàn cục**: Mọi client đều có quyền kích hoạt E-Stop; khi bật, backend phát `Twist(0, 0)` liên tục ở 20Hz để giữ ưu tiên `100` trên `twist_mux`.
3. **Lớp ROS & Phần cứng**: `twist_mux` timeout `0.5s` và watchdog của `hbot_driver` `0.5s` tự ngắt động cơ nếu bản thân `hbot_web_node` gặp sự cố.

---

## 5. Cấu trúc mã nguồn & Các module

| Thành phần | Đường dẫn | Vai trò |
| :--- | :--- | :--- |
| **Core types & Binary framing** | [types.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/types.hpp) | Bitmask kênh, header binary `0x01`/`0x02` |
| **HTTP + WS Server** | [ws_server.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/ws_server.hpp), [ws_server.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/ws_server.cpp) | Phục vụ `/`, `/manual`, `/diagnostics`, `/health`, `/ws` (Boost.Beast) |
| **Teleop Watchdog** | [teleop_watchdog.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/teleop_watchdog.hpp), [teleop_watchdog.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/teleop_watchdog.cpp) | Lease, 300ms deadman timeout, E-Stop, clamp vận tốc |
| **Diagnostics Tracker** | [diagnostics_tracker.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/diagnostics_tracker.hpp), [diagnostics_tracker.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/diagnostics_tracker.cpp) | Đếm Hz/age chính xác cho `/scan`, `/imu`, `/odom`, `/odom_wheel`, `/cmd_vel*`, TF2 |
| **System Metrics** | [sys_metrics.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/sys_metrics.hpp), [sys_metrics.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/sys_metrics.cpp) | Đọc trực tiếp `/proc/stat`, `/proc/meminfo`, `/proc/net/dev`, `statvfs`, nhiệt độ CPU Pi, `getifaddrs` |
| **Wi-Fi Manager** | [wifi_manager.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/wifi_manager.hpp), [wifi_manager.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/wifi_manager.cpp) | Bọc `nmcli` an toàn bằng `fork` + `execvp` (không `shell=True`), polling nền |
| **Map Store** | [map_store.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/map_store.hpp), [map_store.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/map_store.cpp) | SQLite3 (`hbot_maps.db`), tự nhận `$HBOT_WS/maps` và tương thích ngược `/root/hbot_ws/map` |
| **Launch Manager** | [launch_manager.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/launch_manager.hpp), [launch_manager.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/launch_manager.cpp) | Bật/tắt `start_mapping.sh` / `start_navigation.sh` theo process group (`setsid`) |
| **ROS 2 Node** | [web_node.hpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/include/hbot_web/web_node.hpp), [web_node.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/src/web_node.cpp) | Kết nối ROS 2 topics/TF2 với các module và `WsServer` |
| **Frontend Offline** | [web/](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/web) | 3 trang HTML + CSS + Native WS JS (`ws_client.js`, `manual.js`, `diagnostics.js`, `dashboard.js`) |
| **Unit Tests** | [test_hbot_web_core.cpp](file:///home/huy/Code/04_Personal/hbot_ws/src/hbot_web/test/test_hbot_web_core.cpp) | Kiểm thử GTest cho Watchdog, Binary Framing, SQLite, HTTP/WS |

---

## 6. Tham số ROS 2 (Parameters)

| Parameter | Mặc định | Mô tả |
| :--- | :--- | :--- |
| `host` | `"0.0.0.0"` | Địa chỉ bind HTTP/WS server |
| `port` | `80` | Cổng HTTP/WS server |
| `cmd_vel_topic` | `"cmd_vel"` | Topic xuất lệnh teleop (`base_bringup.launch.py` đặt là `cmd_vel_teleop`) |
| `battery_voltage_topic` | `"battery/voltage"` | Topic điện áp pin (`Float32`) |
| `battery_percent_topic` | `"battery/percent"` | Topic phần trăm pin (`Float32`) |
| `use_sim_time` | `false` | Truyền sang `start_mapping.sh` / `start_navigation.sh` |
| `deadman_timeout_ms` | `300` | Thời gian chờ heartbeat tối đa trước khi tự dừng (ms) |
| `max_linear_vel` | `1.0` | Giới hạn cứng vận tốc thẳng ở backend (m/s) |
| `max_angular_vel` | `2.5` | Giới hạn cứng vận tốc góc ở backend (rad/s) |
| `maps_dir` | `""` (auto) | Ghi đè thư mục lưu bản đồ & `hbot_maps.db` |
| `web_root` | `""` (auto) | Ghi đè thư mục chứa HTML/CSS/JS |
| `scripts_dir` | `""` (auto) | Ghi đè thư mục chứa `start_mapping.sh` / `start_navigation.sh` |

---

## 7. Hướng dẫn Biên dịch & Triển khai

### 7.1. Laptop / Dev (ROS 2 Jazzy hoặc Humble)
Nếu trước đó đã từng build bản Python cũ, xóa cache build cũ của `hbot_web` trước khi build lần đầu:
```bash
rm -rf build/hbot_web install/hbot_web
./build_packages.sh hbot_web
```
Chạy thử cục bộ (cổng không cần quyền root):
```bash
source install/setup.bash
ros2 run hbot_web web_node --ros-args -p port:=8080
# Mở trình duyệt:
#   http://localhost:8080/
#   http://localhost:8080/manual
#   http://localhost:8080/diagnostics
```

### 7.2. Cross-compile & Deploy lên Raspberry Pi đang chạy ROS 2 Humble (Phase hiện tại)
Sử dụng container riêng tại [docker/pi-humble/](file:///home/huy/Code/04_Personal/hbot_ws/docker/pi-humble) để biên dịch ARM64 trên `ros:humble-ros-base` mà không làm ảnh hưởng `install_pi/` của Jazzy:
```bash
# 1. Build ARM64 Humble (ra install_pi_humble/hbot_web/)
docker compose -f docker/pi-humble/docker-compose.yaml up --build

# 2. Chỉ đồng bộ riêng package hbot_web sang Pi (giữ nguyên các package Humble khác)
./docker/pi-humble/sync_web_humble.sh root hbot.local /root/hbot_ws

# 3. Khởi động lại service trên Pi
ssh root@hbot.local "systemctl restart hbot_web.service"
```

### 7.3. Cross-compile cho Raspberry Pi chạy ROS 2 Jazzy (tương lai)
[docker/pi/Dockerfile](file:///home/huy/Code/04_Personal/hbot_ws/docker/pi/Dockerfile) đã được bổ sung sẵn `libboost-dev`, `nlohmann-json3-dev`, `libsqlite3-dev`:
```bash
rm -rf build_pi/hbot_web install_pi/hbot_web
docker compose -f docker/pi/docker-compose.yaml build
docker compose -f docker/pi/docker-compose.yaml run --rm hbot_pi_build ./build_packages_pi.sh hbot_web
./sync_to_pi.sh
```
