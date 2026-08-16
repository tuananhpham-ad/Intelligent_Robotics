import math
import os
import re
import shutil
import subprocess
import time
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import String, Int8
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion


# ============================================================
# MODE
# ============================================================

# ODOM = không phụ thuộc AMCL, không cần /amcl_pose.
# Robot phải đặt đúng tâm START trước khi chạy nav.py.
POSE_SOURCE_MODE = "ODOM"

# Hướng robot thật khi đặt ở START.
# 0 độ = hướng +X trên map, thường là hướng từ trái sang phải trong RViz.
# Nếu robot vừa chạy đã lệch/hướng sai 90 độ hoặc 180 độ, sửa số này.
START_YAW_DEG = 0.0


# ============================================================
# DIRECT DRIVE CONFIG
# ============================================================

DIRECT_TIMEOUT_SEC = 45.0

MAX_LINEAR_TARGET = 0.38
MAX_LINEAR_QR = 0.32
MAX_LINEAR_END = 0.36

MIN_LINEAR = 0.04

# Tolerance vào tâm.
TOL_TARGET = 0.075
TOL_QR = 0.10
TOL_END = 0.09

# Xoay tại chỗ trước khi tiến để tránh chạy vòng cung lớn.
# Route turn: xoay tai cho de chinh huong tren duong, roi moi di thang.
PATH_TURN_START_ANGLE = 0.08
PATH_TURN_MIN_SPEED = 0.25
PATH_TURN_MAX_SPEED = 0.65
STRAIGHT_FAST_ANGLE = 0.08
STRAIGHT_SPEED_MULTIPLIER = 1.8

# Hệ số điều khiển.
K_LINEAR = 0.70
K_ANGULAR = 1.15

# QR scan
MAX_QR_SWEEPS = 0
QR_ROTATE_SPEED_QR_A = +0.35
QR_ROTATE_SPEED_QR_B = +0.35
QR_ROTATE_SPEED_QR_C = -0.35
QR_ROTATE_RAMP_TIME = 0.05
ENABLE_QR_SCAN = True

# Destination turn: xoay nhanh khi doi diem dich / sau khi xong nhiem vu.
TURN_AFTER_QR_SPEED = 3.50
TURN_AFTER_QR_RAMP_TIME = 0.02

# Final heading at END. 0 deg means facing +X on the map.
END_YAW_DEG = 0.0
END_YAW_TOLERANCE_DEG = 3.0
END_ALIGN_TIMEOUT_SEC = 8.0
END_TURN_MIN_SPEED = 0.18
END_TURN_MAX_SPEED = 0.45

# Voice timing
IDENTIFY_VOICE_MIN_HOLD_SEC = 1.2
IDENTIFY_VOICE_MAX_HOLD_SEC = 3.5

ARRIVE_VOICE_MIN_HOLD_SEC = 1.5
ARRIVE_VOICE_MAX_HOLD_SEC = 4.0

END_VOICE_MIN_HOLD_SEC = 1.5
END_VOICE_MAX_HOLD_SEC = 4.0

ENABLE_TTS_FALLBACK = True
PUBLISH_VOICE_TOPIC = True


# ============================================================
# VOICE FILE MAP
# ============================================================

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
VOICE_DIR = os.path.join(BASE_DIR, "voice")

VOICE_FILE_MAP = {
    "identify_1": os.path.join(VOICE_DIR, "1.mp3"),
    "identify_2": os.path.join(VOICE_DIR, "2.mp3"),
    "identify_3": os.path.join(VOICE_DIR, "3.mp3"),

    "arrive_1": os.path.join(VOICE_DIR, "1_1.mp3"),
    "arrive_2": os.path.join(VOICE_DIR, "2_2.mp3"),
    "arrive_3": os.path.join(VOICE_DIR, "3_3.mp3"),

    "end": os.path.join(VOICE_DIR, "end.mp3"),
}


# ============================================================
# COORDINATES - GIỮ ĐÚNG THEO BẠN GỬI
#
# Thứ tự bạn đo:
# START,
# QR A,
# Target Point II,
# QR B,
# Target Point I,
# QR C,
# Target Point III,
# END
# ============================================================

POINTS = {
    # "START": [-0.029783, -0.060819, 0.0],
    "START": [0.032679, -0.049736, 6.9389e-18],
    # 0.025325; -0.058359; 1.7185e-08
    # 0.0019813; -0.040509; 1.6653e-16
    # -0.023826; -0.022759; 0

# -0.02492; -0.096195; 0
    "QR_A": [1.9872, -0.24918, 90],
    "QR_B": [1.0328, -1.4323, -90],
    "QR_C": [3.3959, -1.5139, -90],

    "POINT_I": [0.995,-0.82,0], #[0.97,-0.815,0]
    "POINT_II": [2.1155, -0.869, 0.0],

    "POINT_III": [3.2,-0.895,0], #[3.2,-1.0,0],
    "END": [4.2436,-1.7386,0], #
}


# ============================================================
# CALIBRATED GOALS
# ============================================================
# Sửa theo test thực tế:
#
# 1) POINT_II ban đầu lệch 0.30 m về phía POINT_I.
#    Hướng từ POINT_I sang POINT_III là tăng X.
#    Vì vậy POINT_II được đẩy +0.30 m theo X:
#    2.2252492904663086 + 0.30 = 2.5252492904663084
#
# 2) Điểm quét QR dịch gần QR thêm khoảng 0.10 m.
#    QR_A ở phía trên map: y + 0.10
#    QR_B, QR_C ở phía dưới map: y - 0.10
CALIBRATED_GOALS = {
    "QR_A": [2.1594161987304688, -0.2483545184135437, 0.0],
    "QR_B": [1.5248652696609497, -1.5807164669036865, 0.0],
    "QR_C": [3.3326187133789062, -1.6363340377807617, 0.0],

    "POINT_II": [2.5252492904663084, -0.8787347078323364, 0.0],
}

# Route cố định:
# QR A -> Point II
# QR B -> Point I
# QR C -> Point III
# ============================================================
# TARGET CENTER FIX
# ============================================================
# Robot đang dừng ở góc ô vuông 60x60.
# Từ góc vào tâm = 0.30 m theo X và 0.30 m theo Y.
#
# Mặc định dưới đây là fix kiểu:
# góc trên-trái -> tâm ô
#
# Nếu sau khi chạy robot lệch sang góc đối diện, chỉ đổi dấu 2 dòng này:
# +0.30 / -0.30 / +0.30 / -0.30
TARGET_CENTER_OFFSET_X = 0.00
TARGET_CENTER_OFFSET_Y = 0.00

TARGET_POINT_NAMES = ["POINT_I", "POINT_II", "POINT_III"]

QR_RESULT_TARGETS = {
    1: "POINT_I",
    2: "POINT_II",
    3: "POINT_III",
}


TASKS = [
    {
        "label": "A",
        "qr_point": "QR_A",
    },
    {
        "label": "B",
        "qr_point": "QR_B",
    },
    {
        "label": "C",
        "qr_point": "QR_C",
    },
]


class DirectCoordinateNavigator(Node):
    def __init__(self):
        super().__init__("direct_coordinate_navigator")

        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.voice_pub = self.create_publisher(Int8, "/Voice", 10)

        # TurtleBot4 /odom thường dùng BEST_EFFORT.
        # Nếu dùng QoS mặc định RELIABLE thì sẽ bị lỗi:
        # "offering incompatible QoS ... RELIABILITY"
        self.odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.pose_lock = Lock()

        self.odom_x = None
        self.odom_y = None
        self.odom_yaw = None

        self.odom_zero_x = None
        self.odom_zero_y = None
        self.odom_zero_yaw = None

        self.qr_lock = Lock()
        self.qr_data = None

        self.odom_sub = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            self.odom_qos
        )

        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self.amcl_pose_callback,
            self.odom_qos
        )

        self.qr_sub = self.create_subscription(
            String,
            "/qr_track_result",
            self.qr_callback,
            10
        )

        self.amcl_x = None
        self.amcl_y = None
        self.amcl_yaw = None
        self.last_amcl_time = 0.0

    # ========================================================
    # CALLBACKS
    # ========================================================

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, yaw = euler_from_quaternion(quat)

        with self.pose_lock:
            self.odom_x = msg.pose.pose.position.x
            self.odom_y = msg.pose.pose.position.y
            self.odom_yaw = yaw

            # Lấy odom hiện tại làm gốc START.
            # Vì vậy phải đặt robot đúng tâm START trước khi chạy nav.py.
            if self.odom_zero_x is None:
                self.odom_zero_x = self.odom_x
                self.odom_zero_y = self.odom_y
                self.odom_zero_yaw = self.odom_yaw

    def amcl_pose_callback(self, msg):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, yaw = euler_from_quaternion(quat)

        with self.pose_lock:
            self.amcl_x = msg.pose.pose.position.x
            self.amcl_y = msg.pose.pose.position.y
            self.amcl_yaw = yaw
            self.last_amcl_time = time.perf_counter()

    def qr_callback(self, msg):
        with self.qr_lock:
            self.qr_data = msg.data

    # ========================================================
    # POSE
    # ========================================================

    def spin_once_safe(self, timeout_sec=0.0):
        try:
            rclpy.spin_once(self, timeout_sec=timeout_sec)
        except Exception:
            pass

    def angle_normalize(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    def get_pose_from_odom_as_map(self):
        with self.pose_lock:
            if (
                self.odom_x is None or self.odom_y is None or self.odom_yaw is None
                or self.odom_zero_x is None or self.odom_zero_y is None or self.odom_zero_yaw is None
            ):
                return None

            odom_x = self.odom_x
            odom_y = self.odom_y
            odom_yaw = self.odom_yaw

            odom_zero_x = self.odom_zero_x
            odom_zero_y = self.odom_zero_y
            odom_zero_yaw = self.odom_zero_yaw

        start_x = float(POINTS["START"][0])
        start_y = float(POINTS["START"][1])
        start_yaw = math.radians(float(START_YAW_DEG))

        dx_odom = odom_x - odom_zero_x
        dy_odom = odom_y - odom_zero_y

        yaw_offset = self.angle_normalize(start_yaw - odom_zero_yaw)

        cos_o = math.cos(yaw_offset)
        sin_o = math.sin(yaw_offset)

        map_dx = cos_o * dx_odom - sin_o * dy_odom
        map_dy = sin_o * dx_odom + cos_o * dy_odom

        map_x = start_x + map_dx
        map_y = start_y + map_dy
        map_yaw = self.angle_normalize(odom_yaw + yaw_offset)

        return map_x, map_y, map_yaw, "ODOM"

    def get_pose_from_amcl(self):
        with self.pose_lock:
            if self.amcl_x is None or self.amcl_y is None or self.amcl_yaw is None:
                return None

            if time.perf_counter() - self.last_amcl_time > 1.5:
                return None

            return self.amcl_x, self.amcl_y, self.amcl_yaw, "AMCL"

    def get_current_pose(self):
        # Mặc định dùng ODOM để bỏ lỗi /amcl_pose.
        if POSE_SOURCE_MODE == "ODOM":
            return self.get_pose_from_odom_as_map()

        if POSE_SOURCE_MODE == "AMCL":
            return self.get_pose_from_amcl()

        # AUTO nếu sau này muốn dùng.
        pose = self.get_pose_from_amcl()
        if pose is not None:
            return pose

        return self.get_pose_from_odom_as_map()

    def wait_for_pose(self, timeout_sec=8.0):
        start = time.perf_counter()
        last_log = 0.0

        while rclpy.ok() and time.perf_counter() - start < timeout_sec:
            self.spin_once_safe(timeout_sec=0.05)

            pose = self.get_current_pose()
            if pose is not None:
                x, y, yaw, source = pose
                self.get_logger().info(
                    f"Pose ready from {source}: x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f} deg"
                )
                return True

            now = time.perf_counter()
            if now - last_log > 2.0:
                self.get_logger().warn(
                    "Waiting for pose. Need /odom at minimum."
                )
                last_log = now

        self.get_logger().error(
            "No pose source. Check: ros2 topic echo /odom --once"
        )
        return False

    def get_goal_point(self, point_name):
        """
        Dùng tọa độ đã hiệu chỉnh nếu có.
        Nếu không có trong CALIBRATED_GOALS thì dùng POINTS gốc.
        """
        # if point_name in CALIBRATED_GOALS:
        #     return CALIBRATED_GOALS[point_name]

        return POINTS[point_name]

    def distance_to(self, point_name):
        pose = self.get_current_pose()
        if pose is None:
            return None

        x, y, _, _ = pose
        goal = self.get_goal_point(point_name)

        dx = float(goal[0]) - x
        dy = float(goal[1]) - y

        return math.sqrt(dx * dx + dy * dy)

    # ========================================================
    # MOVEMENT
    # ========================================================

    def stop_robot(self, repeat=8, sleep_sec=0.015):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0

        for _ in range(repeat):
            if not rclpy.ok():
                return
            self.cmd_vel_pub.publish(msg)
            time.sleep(sleep_sec)

    def turn_in_place_180_fast(self, reason="before moving to next point"):
        rotate_speed = TURN_AFTER_QR_SPEED
        turn_duration = math.pi / abs(rotate_speed)

        self.stop_robot(repeat=3, sleep_sec=0.01)
        self.get_logger().info(
            f"Turn 180 degrees {reason}. speed={rotate_speed:.2f} rad/s, duration={turn_duration:.2f}s"
        )

        start = time.perf_counter()
        while rclpy.ok() and time.perf_counter() - start < turn_duration:
            elapsed = time.perf_counter() - start
            ramp_factor = min(1.0, max(0.90, elapsed / TURN_AFTER_QR_RAMP_TIME))

            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = rotate_speed * ramp_factor
            self.cmd_vel_pub.publish(twist)

            self.spin_once_safe(timeout_sec=0.005)
            time.sleep(0.025)

        self.stop_robot(repeat=5, sleep_sec=0.01)
        self.clear_qr()

    def turn_in_place_180_after_qr(self):
        self.turn_in_place_180_fast(reason="after QR scan")

    def turn_to_yaw(self, target_yaw_deg, reason="align heading"):
        target_yaw = math.radians(float(target_yaw_deg))
        tolerance = math.radians(float(END_YAW_TOLERANCE_DEG))

        self.stop_robot(repeat=5, sleep_sec=0.01)
        self.get_logger().info(
            f"Turn to yaw {target_yaw_deg:.1f} deg: {reason}"
        )

        start = time.perf_counter()
        close_count = 0

        while rclpy.ok() and time.perf_counter() - start < END_ALIGN_TIMEOUT_SEC:
            self.spin_once_safe(timeout_sec=0.01)

            pose = self.get_current_pose()
            if pose is None:
                time.sleep(0.02)
                continue

            _, _, yaw, source = pose
            yaw_error = self.angle_normalize(target_yaw - yaw)

            if abs(yaw_error) <= tolerance:
                close_count += 1
            else:
                close_count = 0

            if close_count >= 5:
                self.stop_robot(repeat=10, sleep_sec=0.015)
                self.get_logger().info(
                    f"Heading aligned: yaw={math.degrees(yaw):.1f} deg, src={source}"
                )
                return True

            angular_speed = self.clamp(
                abs(K_ANGULAR * yaw_error),
                END_TURN_MIN_SPEED,
                END_TURN_MAX_SPEED
            )

            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = math.copysign(angular_speed, yaw_error)
            self.cmd_vel_pub.publish(twist)

            time.sleep(0.025)

        self.stop_robot(repeat=20, sleep_sec=0.015)
        self.get_logger().error(
            f"Timeout while turning to yaw {target_yaw_deg:.1f} deg."
        )
        return False

    def get_drive_profile(self, point_name):
        if point_name.startswith("QR_"):
            return TOL_QR, MAX_LINEAR_QR

        if point_name == "END":
            return TOL_END, MAX_LINEAR_END

        return TOL_TARGET, MAX_LINEAR_TARGET

    def direct_go_to(self, point_name, timeout_sec=DIRECT_TIMEOUT_SEC):
        goal = self.get_goal_point(point_name)
        tolerance, max_linear = self.get_drive_profile(point_name)

        self.get_logger().info(
            f"DIRECT go to {point_name}: x={goal[0]:.3f}, y={goal[1]:.3f}, tolerance={tolerance:.3f}"
        )

        start = time.perf_counter()
        close_count = 0
        last_log = 0.0

        while rclpy.ok() and time.perf_counter() - start < timeout_sec:
            self.spin_once_safe(timeout_sec=0.005)

            pose = self.get_current_pose()
            if pose is None:
                time.sleep(0.02)
                continue

            x, y, yaw, source = pose

            dx = float(goal[0]) - x
            dy = float(goal[1]) - y
            dist = math.sqrt(dx * dx + dy * dy)

            if dist <= tolerance:
                close_count += 1
            else:
                close_count = 0

            if close_count >= 4:
                self.stop_robot(repeat=10, sleep_sec=0.015)
                self.get_logger().info(
                    f"ARRIVED {point_name}: distance={dist:.3f} m, pose_source={source}"
                )
                return True

            target_angle = math.atan2(dy, dx)
            angle_error = self.angle_normalize(target_angle - yaw)

            twist = Twist()

            # Xoay tại chỗ trước nếu lệch hướng đáng kể để tránh chạy vòng cung lớn.
            if abs(angle_error) > PATH_TURN_START_ANGLE:
                angular_speed = self.clamp(
                    abs(K_ANGULAR * angle_error),
                    PATH_TURN_MIN_SPEED,
                    PATH_TURN_MAX_SPEED
                )
                twist.linear.x = 0.0
                twist.angular.z = math.copysign(angular_speed, angle_error)
            else:
                speed = self.clamp(K_LINEAR * dist, MIN_LINEAR, max_linear)
                if abs(angle_error) < STRAIGHT_FAST_ANGLE:
                    speed = min(speed * STRAIGHT_SPEED_MULTIPLIER, max_linear)
                # print(speed)

                # Gần đích thì giảm tốc để không vượt quá tâm.
                if dist < 0.35:
                    speed = min(speed, 0.14)
                if dist < 0.18:
                    speed = min(speed, 0.08)

                # Khi còn hơi lệch hướng thì giảm tốc, không cua vòng rộng.
                twist.linear.x = speed
                twist.angular.z = 0.0

            self.cmd_vel_pub.publish(twist)

            now = time.perf_counter()
            if now - last_log > 1.0:
                self.get_logger().info(
                    f"{point_name}: dist={dist:.3f}, angle_err={math.degrees(angle_error):.1f} deg, pose=({x:.3f},{y:.3f}), src={source}"
                    )
                last_log = now

            time.sleep(0.03)

        self.stop_robot(repeat=30, sleep_sec=0.015)
        final_dist = self.distance_to(point_name)

        self.get_logger().error(
            f"TIMEOUT at {point_name}. Final distance={final_dist}"
        )
        return False

    # ========================================================
    # QR
    # ========================================================

    def clear_qr(self):
        with self.qr_lock:
            self.qr_data = None

    def get_qr(self):
        with self.qr_lock:
            return self.qr_data

    def parse_qr_number(self, raw_data):
        if raw_data is None:
            return None

        text = str(raw_data).strip()
        match = re.search(r"[123]", text)

        if not match:
            return None

        return int(match.group(0))

    def get_qr_rotate_speed(self, qr_label):
        if qr_label == "A":
            return QR_ROTATE_SPEED_QR_A

        if qr_label == "B":
            return QR_ROTATE_SPEED_QR_B

        if qr_label == "C":
            return QR_ROTATE_SPEED_QR_C

        return QR_ROTATE_SPEED_QR_A

    def rotate_until_qr_seen(self, qr_label):
        """
        Scan QR theo yêu cầu mới:
        - Xoay 180 độ theo hướng đã fix cho QR đó.
        - Nếu không thấy QR, xoay ngược lại 180 độ.
        - Lặp lại cho tới khi thấy QR.
        """
        self.stop_robot(repeat=6, sleep_sec=0.015)
        self.clear_qr()

        base_speed = self.get_qr_rotate_speed(qr_label)
        full_turn_duration = (2.0 * math.pi) / abs(base_speed)

        sweep_count = 0

        self.get_logger().info(
            f"QR {qr_label}: 360-degree scan. speed={base_speed:.2f} rad/s, duration={full_turn_duration:.2f}s"
        )

        while rclpy.ok():
            sweep_count += 1

            # Xoay tron 360 do theo huong da fix.
            directions = [base_speed]

            for direction_index, rotate_speed in enumerate(directions, start=1):
                direction_name = "full-360"

                self.get_logger().info(
                    f"QR {qr_label}: sweep #{sweep_count}, {direction_name}, speed={rotate_speed:.2f}"
                )

                sweep_start = time.perf_counter()

                while rclpy.ok() and time.perf_counter() - sweep_start < full_turn_duration:
                    twist = Twist()
                    twist.linear.x = 0.0
                    twist.angular.z = rotate_speed
                    self.cmd_vel_pub.publish(twist)

                    self.spin_once_safe(timeout_sec=0.005)

                    raw_qr = self.get_qr()
                    qr_number = self.parse_qr_number(raw_qr)

                    if qr_number in [1, 2, 3]:
                        self.stop_robot(repeat=8, sleep_sec=0.015)

                        self.get_logger().info(
                            f"QR {qr_label} detected: raw='{raw_qr}', parsed={qr_number}"
                        )

                        self.say_identify(qr_number)
                        return qr_number

                    time.sleep(0.025)

            if MAX_QR_SWEEPS > 0 and sweep_count >= MAX_QR_SWEEPS:
                self.get_logger().error(f"QR {qr_label}: not found after {MAX_QR_SWEEPS} sweeps.")
                return None

        self.stop_robot()
        return None

    # ========================================================
    # VOICE
    # ========================================================

    def publish_voice_code(self, code):
        if not PUBLISH_VOICE_TOPIC:
            return

        try:
            msg = Int8()
            msg.data = int(code)
            self.voice_pub.publish(msg)
        except Exception as e:
            self.get_logger().warn(f"Publish voice code failed: {e}")

    def run_tts_fallback(self, text):
        if not ENABLE_TTS_FALLBACK:
            return False

        try:
            if shutil.which("espeak"):
                subprocess.Popen(
                    ["espeak", "-s", "140", "-a", "180", str(text)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL
                )
                return True

            if shutil.which("spd-say"):
                subprocess.Popen(
                    ["spd-say", "-r", "-20", str(text)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL
                )
                return True

        except Exception as e:
            self.get_logger().warn(f"TTS fallback failed: {e}")

        return False

    def play_voice_file(self, file_path, text, min_hold_sec, max_hold_sec):
        self.stop_robot(repeat=10, sleep_sec=0.02)

        played = False
        pygame_module = None

        if file_path and os.path.exists(file_path):
            try:
                import pygame
                pygame_module = pygame

                if not pygame.mixer.get_init():
                    pygame.mixer.init()

                pygame.mixer.music.stop()
                pygame.mixer.music.load(file_path)
                pygame.mixer.music.play()

                self.get_logger().info(f"Playing voice file: {file_path}")
                played = True

            except Exception as e:
                self.get_logger().warn(f"Failed to play mp3 file {file_path}: {e}")
        else:
            self.get_logger().warn(f"Voice file not found: {file_path}")

        if not played:
            self.run_tts_fallback(text)

        start_time = time.perf_counter()

        while rclpy.ok():
            elapsed = time.perf_counter() - start_time

            music_busy = False
            if played and pygame_module is not None:
                try:
                    music_busy = pygame_module.mixer.music.get_busy()
                except Exception:
                    music_busy = False

            if elapsed >= min_hold_sec and (not music_busy or elapsed >= max_hold_sec):
                break

            self.stop_robot(repeat=1, sleep_sec=0.02)
            self.spin_once_safe(timeout_sec=0.005)

    def say_identify(self, point_number):
        point_number = int(point_number)
        text = f"Identify as point {point_number}"

        self.stop_robot(repeat=10, sleep_sec=0.02)
        self.get_logger().info(f"VOICE: {text}")

        self.publish_voice_code(point_number)

        self.play_voice_file(
            file_path=VOICE_FILE_MAP.get(f"identify_{point_number}"),
            text=text,
            min_hold_sec=IDENTIFY_VOICE_MIN_HOLD_SEC,
            max_hold_sec=IDENTIFY_VOICE_MAX_HOLD_SEC
        )

    def say_arrive(self, point_number):
        point_number = int(point_number)
        arrive_code = 10 + point_number
        text = f"Arrive at point {point_number}"

        self.stop_robot(repeat=10, sleep_sec=0.02)
        self.get_logger().info(f"VOICE: {text}")

        self.publish_voice_code(arrive_code)

        self.play_voice_file(
            file_path=VOICE_FILE_MAP.get(f"arrive_{point_number}"),
            text=text,
            min_hold_sec=ARRIVE_VOICE_MIN_HOLD_SEC,
            max_hold_sec=ARRIVE_VOICE_MAX_HOLD_SEC
        )

    def say_end(self):
        text = "Arrive at end"

        self.stop_robot(repeat=10, sleep_sec=0.02)
        self.get_logger().info(f"VOICE: {text}")

        self.publish_voice_code(20)

        self.play_voice_file(
            file_path=VOICE_FILE_MAP.get("end"),
            text=text,
            min_hold_sec=END_VOICE_MIN_HOLD_SEC,
            max_hold_sec=END_VOICE_MAX_HOLD_SEC
        )

    # ========================================================
    # TASKS
    # ========================================================

    def do_fixed_task(self, task):
        qr_label = task["label"]
        qr_point = task["qr_point"]

        self.get_logger().info(
            f"===== TASK QR {qr_label}: {qr_point} -> dynamic target by scanned QR ====="
        )

        if not self.direct_go_to(qr_point):
           self.get_logger().warn(
                f"TASK QR {qr_label}: timeout before reaching {qr_point}; scanning QR from current pose."
           )
           self.stop_robot(repeat=10, sleep_sec=0.02)

        if not ENABLE_QR_SCAN:
            self.get_logger().error("QR scan is disabled, so no dynamic target can be selected.")
            return False

        qr_result = self.rotate_until_qr_seen(qr_label=qr_label)

        if qr_result is None:
            self.get_logger().error(f"TASK QR {qr_label}: QR not detected.")
            return False

        target_point = QR_RESULT_TARGETS.get(qr_result)
        if target_point is None:
            self.get_logger().error(f"TASK QR {qr_label}: invalid QR result {qr_result}.")
            return False

        point_number = int(qr_result)
        self.get_logger().info(
            f"TASK QR {qr_label}: scanned QR result {qr_result} -> go to {target_point}"
        )

        self.turn_in_place_180_after_qr()

        if not self.direct_go_to(target_point):
            return False

        self.say_arrive(point_number)
        return True

    def run_all_tasks(self):
        self.get_logger().info("Mission start.")
        self.get_logger().info("Using ODOM pose source. Place robot center at START before running.")

        if not self.wait_for_pose(timeout_sec=8.0):
            return

        # Không phát voice tại Start.

        for task_index, task in enumerate(TASKS):
            if not self.do_fixed_task(task):
                self.get_logger().error(f"Mission stopped at QR {task['label']}.")
                return

            is_last_task = task_index == len(TASKS) - 1
            if not is_last_task:
                self.turn_in_place_180_fast(reason=f"after completing QR {task['label']}")

        if not self.turn_to_yaw(
            END_YAW_DEG,
            reason="after completing QR C, before moving to END, face +X axis"
        ):
            self.get_logger().error("Mission stopped after QR C before moving to END.")
            return

        if not self.direct_go_to("END"):
            self.get_logger().error("Mission stopped before END.")
            return

        if not self.turn_to_yaw(END_YAW_DEG, reason="at END, face +X axis"):
            self.get_logger().error("Mission stopped at END before final heading alignment.")
            return

        self.say_end()
        self.get_logger().info("Mission completed successfully.")

    def shutdown_nodes(self):
        self.stop_robot()


def main():
    rclpy.init()

    navigator = DirectCoordinateNavigator()

    try:
        navigator.run_all_tasks()
    except KeyboardInterrupt:
        navigator.stop_robot()
    finally:
        navigator.shutdown_nodes()
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
