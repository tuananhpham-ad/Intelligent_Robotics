# Intelligent Robotics với TurtleBot 4

Workspace ROS 2 phục vụ các bài thực hành robot thông minh trên TurtleBot 4. Dự án hỗ trợ tạo và lưu bản đồ, định vị và điều hướng bằng Nav2, tuần tra qua các waypoint, nhận dạng mã QR, phát thông báo bằng âm thanh và điều khiển robot chạy theo các quỹ đạo hình học.

## Chức năng chính

- Tạo bản đồ bằng `slam_toolbox` và lưu bản đồ qua `nav2_map_server`.
- Định vị trên bản đồ có sẵn và điều hướng bằng Nav2.
- Di chuyển tới một hoặc nhiều waypoint được lưu trong tệp CSV.
- Đọc mã QR từ camera OAK-D và công bố kết quả trên `/qr_track_result`.
- Phát tệp MP3 tương ứng với nội dung QR hoặc lệnh trên topic `/Voice`.
- Chạy các quỹ đạo hình vuông, hình số 8 và ngôi sao bằng phản hồi odometry.
- Hiển thị đường đi thực tế của robot trên RViz qua topic `/robot_path`.

## Các package trong workspace

| Package | Mô tả |
| --- | --- |
| `turtlebot4_navigation` | Cấu hình và launch file cho SLAM, localization và Nav2 |
| `turtlebot4_description` | Mô hình URDF của TurtleBot 4 |
| `turtlebot4_node`, `turtlebot4_msgs` | Node và message dùng bởi TurtleBot 4 |
| `nav_goal` | Điều hướng tới một hoặc nhiều điểm |
| `qr_track_alvar` | Quét QR và thực hiện nhiệm vụ tuần tra–phát âm thanh |
| `qr_code_voice_node` | Nhận kết quả QR hoặc lệnh `/Voice` để phát MP3 |
| `cmd_vel_publisher` | Xuất lệnh vận tốc mẫu trên `/cmd_vel` |
| `pattern_trajectory` | Điều khiển robot chạy các quỹ đạo hình học |
| `path_node` | Chuyển dữ liệu `/odom` thành `nav_msgs/Path` để hiển thị trên RViz |

## Yêu cầu

- Ubuntu 22.04 và ROS 2 Humble.
- TurtleBot 4 đã được bringup; các topic cảm biến như `/odom`, `/scan` và topic camera OAK-D đã hoạt động.
- Các gói ROS 2 TurtleBot 4, Nav2, `slam_toolbox`, `cv_bridge` và `teleop_twist_keyboard`.
- Python 3 với OpenCV và Pygame (`python3-opencv`, `python3-pygame`).

Các lệnh bên dưới giả sử workspace được đặt tại `~/training_code`, đúng với các đường dẫn mặc định hiện có trong dự án. Nếu dùng thư mục khác, xem mục [Cấu hình dữ liệu](#cấu-hình-dữ-liệu).

## Cài đặt và build

```bash
cd ~/training_code
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Mỗi terminal mới cần source ROS 2 và workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/training_code/install/setup.bash
```

Nếu đang chạy trực tiếp trên TurtleBot 4 và bringup không hoạt động, kiểm tra dịch vụ trước khi chạy nhiệm vụ:

```bash
sudo systemctl restart turtlebot4.service
ros2 topic list
```

## Sử dụng

### 1. Tạo và lưu bản đồ

Mở SLAM:

```bash
ros2 launch turtlebot4_navigation slam.launch.py
```

Trong terminal khác, điều khiển robot để quét môi trường:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Lưu bản đồ sau khi quét xong:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/training_code/src/turtlebot4_navigation/maps/map
```

Script `gmapping.sh` mở đồng thời SLAM, RViz và teleop; `save_map.sh` lưu nhanh vào đường dẫn bản đồ mặc định.

### 2. Định vị và chạy Nav2

Khởi chạy localization với bản đồ mong muốn:

```bash
ros2 launch turtlebot4_navigation localization.launch.py \
  map:=$HOME/training_code/src/turtlebot4_navigation/maps/map.yaml
```

Trong terminal khác:

```bash
ros2 launch turtlebot4_navigation nav2.launch.py
```

Sau khi đặt đúng initial pose trên RViz và Nav2 đã active, có thể chạy node điều hướng:

```bash
ros2 run nav_goal single_point_nav
# hoặc
ros2 run nav_goal multi_point_nav
```

`go.sh` là script tiện ích mở localization, Nav2, RViz và node quét QR trong nhiều tab terminal. Script này đang sử dụng cố định đường dẫn `~/training_code`.

### 3. Quét QR

```bash
ros2 run qr_track_alvar qr_scanner
```

Kiểm tra kết quả:

```bash
ros2 topic echo /qr_track_result
```

Camera mặc định là `/oakd/rgb/preview/image_raw/compressed`. Có thể đổi topic khi chạy:

```bash
ros2 run qr_track_alvar qr_scanner --ros-args \
  -p camera_topic:=/ten/topic/camera/compressed
```

### 4. Chạy nhiệm vụ tuần tra, QR và âm thanh

Robot phải được định vị và Nav2 phải active trước khi chạy:

```bash
ros2 launch qr_track_alvar qr_voice_patrol.launch.py \
  waypoints_file:=$HOME/training_code/coordinates.csv \
  audio_directory:=$HOME/training_code/voice
```

Launch file sẽ chạy đồng thời node quét QR và node tuần tra. Robot lần lượt tới các waypoint, chờ mã QR mới, phát `<nội_dung_QR>.mp3`, rồi phát `end.mp3` khi hoàn thành.

Để chỉ chạy chuỗi quét QR và phát âm thanh:

```bash
ros2 launch qr_code_voice_node qr_code_voice.launch.py \
  run_voice_node:=true \
  voice_dir:=$HOME/training_code/voice
```

### 5. Chạy quỹ đạo hình học

Khởi động robot và odometry trước, sau đó chạy:

```bash
ros2 launch pattern_trajectory experiment4.launch.py
```

Trong RViz, đặt **Fixed Frame** là `odom`, thêm display **Path** và chọn topic `/robot_path`.

Ví dụ chỉ chạy hình vuông với tốc độ thấp:

```bash
ros2 run pattern_trajectory pattern_trajectory --ros-args \
  -p patterns:="['square']" \
  -p linear_speed:=0.10
```

Chi tiết tham số điều khiển nằm tại [`src/pattern_trajectory/README.md`](src/pattern_trajectory/README.md).

## Cấu hình dữ liệu

### Waypoint

Mỗi dòng trong tệp waypoint có dạng:

```text
[x, y, yaw_deg]
```

- `coordinates.csv`: danh sách waypoint dùng cho nhiệm vụ tuần tra mới.
- `points/qr_code_points.csv`: các vị trí quét QR dùng bởi `nav_goal/multi_point_nav.py`.
- `points/wirefram_points.csv`: các đích tương ứng với kết quả QR và điểm kết thúc.

Launch `qr_voice_patrol.launch.py` mặc định tìm `config/coordinates.csv` trong package `qr_track_alvar`, nhưng tệp này hiện chưa có trong repo. Vì vậy, hãy truyền `waypoints_file` như ví dụ ở trên.

`multi_point_nav.py` hiện đọc trực tiếp từ `/home/turtlebot4/training_code/points/`. Nếu workspace nằm ở nơi khác, cần sửa hai đường dẫn ở cuối tệp này trước khi build lại.

### Âm thanh

Thư mục `voice/` chứa:

- `1.mp3`, `2.mp3`, `3.mp3`: thông báo khi nhận diện QR.
- `1_1.mp3`, `2_2.mp3`, `3_3.mp3`: thông báo khi tới đích tương ứng.
- `end.mp3`: thông báo kết thúc nhiệm vụ.

Tên tệp phải khớp với payload của QR. Pygame cần thiết bị âm thanh hoạt động; nếu node không phát tiếng, kiểm tra mixer và quyền truy cập thiết bị audio.

## Topic thường dùng

| Topic | Kiểu dữ liệu | Vai trò |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Lệnh vận tốc robot |
| `/odom` | `nav_msgs/Odometry` | Odometry |
| `/scan` | `sensor_msgs/LaserScan` | Dữ liệu LiDAR |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Pose từ AMCL |
| `/qr_track_result` | `std_msgs/String` | Nội dung QR nhận dạng được |
| `/Voice` | `std_msgs/Int8` | Lệnh phát âm thanh |
| `/robot_path` | `nav_msgs/Path` | Đường đi để hiển thị trên RViz |

## Cấu trúc thư mục

```text
.
├── src/                  # Các package ROS 2
├── points/               # Waypoint cho nhiệm vụ QR cũ
├── voice/                # Tệp âm thanh MP3
├── figure/               # Hình ảnh của báo cáo/thí nghiệm
├── doc/                  # Tài liệu môn học
├── coordinates.csv       # Waypoint cho nhiệm vụ tuần tra
├── gmapping.sh           # Mở SLAM, RViz và teleop
├── save_map.sh           # Lưu bản đồ
└── go.sh                 # Mở localization, Nav2, RViz và QR scanner
```

## Lưu ý an toàn và xử lý lỗi

- Thử ở tốc độ thấp, trong khu vực trống và luôn sẵn sàng dừng robot.
- Không chạy đồng thời nhiều node cùng xuất lệnh lên `/cmd_vel`.
- Kiểm tra nhanh dữ liệu bằng `ros2 topic echo /odom`, `ros2 topic echo /scan` và `ros2 topic echo /qr_track_result`.
- Nếu package mới build không được tìm thấy, chạy lại `source install/setup.bash` trong terminal hiện tại.
- Nếu localization không ổn định, xác nhận đúng bản đồ, initial pose và frame TF trước khi gửi goal.

## Tài liệu bổ sung

- [`src/qr_track_alvar/README.md`](src/qr_track_alvar/README.md): nhiệm vụ điều hướng–QR–âm thanh.
- [`src/pattern_trajectory/README.md`](src/pattern_trajectory/README.md): quỹ đạo hình học và cách hiển thị trên RViz.
- `doc/`: tài liệu và slide các buổi thực hành.
