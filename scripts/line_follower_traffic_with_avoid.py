#!/usr/bin/env python
# coding=utf-8
from __future__ import print_function
"""巡线控制模块 —— 纯巡线逻辑
   输入 0/1/2 控制: 0=左环岛  1=直行巡线  2=右环岛
   新增：雷达挡板检测与麦克纳姆横移避障

用法:
   python line_follower.py           # 静默模式 (推荐，控制台干净)
   python line_follower.py --debug   # 调试模式 (显示摄像头画面和详细日志)
"""

import os
import sys

# ---- 抑制 OpenCV/Qt 后台杂散日志 (必须在 import cv2 之前) ----
os.environ['QT_LOGGING_RULES'] = '*.debug=false;qt.qpa.*=false'

import math
import cv2
import threading
import argparse
import time
import subprocess
from contextlib import contextmanager

import rospy
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from actionlib_msgs.msg import GoalID
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Empty


# Python 2/3 兼容
try:
    input_func = raw_input   # Python 2
except NameError:
    input_func = input       # Python 3


# 缓存 /dev/null 句柄，避免每周期重复 open()
_DEVNULL = open(os.devnull, 'w')


# 红绿灯识别和巡线分别维护相机 profile。v4l2 控制是设备级状态，
# 每个阶段开始前都会重新写入对应 profile，便于后续分开调参。
TRAFFIC_CAMERA_CONTROLS = (
    ("brightness", 40),
    ("contrast", 70),
    ("saturation", 50),
    ("hue", 0),
    ("white_balance_temperature_auto", 1),
    ("gamma", 100),
    ("power_line_frequency", 1),
    ("sharpness", 50),
    ("backlight_compensation", 0),
    ("exposure_auto", 1),
    ("exposure_absolute", 110),
    ("exposure_auto_priority", 0),
    ("focus_auto", 0),
    ("focus_absolute", 51),
    ("zoom_absolute", 0),
)

LINE_FOLLOW_CAMERA_CONTROLS = (
    ("brightness", 60),
    ("contrast", 50),
    ("saturation", 50),
    ("hue", 0),
    ("white_balance_temperature_auto", 1),
    ("gamma", 300),
    ("power_line_frequency", 1),
    ("sharpness", 25),
    ("backlight_compensation", 0),
    ("exposure_auto", 1),
    ("exposure_absolute", 320),
    ("exposure_auto_priority", 0),
    ("focus_auto", 0),
    ("focus_absolute", 51),
    ("zoom_absolute", 0),
)


def merged_camera_control_names(*profiles):
    names = []
    seen = set()
    for controls in profiles:
        for name, _ in controls:
            if name not in seen:
                names.append(name)
                seen.add(name)
    return names


def _camera_device_path(camera_id):
    return "/dev/video%d" % camera_id


def _decode_output(output):
    if output is None:
        return ""
    if not isinstance(output, str):
        return output.decode("utf-8", "ignore")
    return output


def _run_v4l2_ctl(args, verbose=False):
    try:
        return _decode_output(subprocess.check_output(args, stderr=subprocess.STDOUT))
    except OSError as e:
        if verbose:
            print("[Camera] v4l2-ctl 不可用，跳过摄像头参数设置: %s" % e)
    except subprocess.CalledProcessError as e:
        if verbose:
            print("[Camera] v4l2-ctl 执行失败: %s" % _decode_output(e.output))
    return None


def snapshot_camera_controls(device, control_names, verbose=False):
    snapshot = []
    for name in control_names:
        output = _run_v4l2_ctl(
            ["v4l2-ctl", "-d", device, "--get-ctrl=%s" % name],
            verbose)
        if not output or ":" not in output:
            continue
        try:
            value = int(output.strip().split(":")[-1].strip())
            snapshot.append((name, value))
        except ValueError:
            if verbose:
                print("[Camera] 无法解析参数 %s: %s" % (name, output.strip()))
    return snapshot


def apply_camera_controls(device, controls, verbose=False, label="摄像头参数"):
    if not controls:
        return
    for name, value in controls:
        _run_v4l2_ctl(
            ["v4l2-ctl", "-d", device, "--set-ctrl=%s=%s" % (name, value)],
            verbose)
    if verbose:
        print("[Camera] 已应用%s: %s" %
              (label, ", ".join(["%s=%s" % item for item in controls])))


def apply_opencv_camera_controls(cap, controls, verbose=False, label="摄像头参数"):
    if cap is None or not controls:
        return
    profile = dict(controls)
    prop_map = (
        ("brightness", getattr(cv2, "CAP_PROP_BRIGHTNESS", None)),
        ("contrast", getattr(cv2, "CAP_PROP_CONTRAST", None)),
        ("saturation", getattr(cv2, "CAP_PROP_SATURATION", None)),
        ("hue", getattr(cv2, "CAP_PROP_HUE", None)),
        ("white_balance_temperature_auto", getattr(cv2, "CAP_PROP_AUTO_WB", None)),
        ("gamma", getattr(cv2, "CAP_PROP_GAMMA", None)),
        ("sharpness", getattr(cv2, "CAP_PROP_SHARPNESS", None)),
        ("exposure_auto", getattr(cv2, "CAP_PROP_AUTO_EXPOSURE", None)),
        ("exposure_absolute", getattr(cv2, "CAP_PROP_EXPOSURE", None)),
        ("focus_auto", getattr(cv2, "CAP_PROP_AUTOFOCUS", None)),
        ("focus_absolute", getattr(cv2, "CAP_PROP_FOCUS", None)),
        ("zoom_absolute", getattr(cv2, "CAP_PROP_ZOOM", None)),
    )
    for name, prop in prop_map:
        if prop is None or name not in profile:
            continue
        try:
            cap.set(prop, profile[name])
        except Exception as e:
            if verbose:
                print("[Camera] OpenCV设置%s失败: %s" % (name, e))
    if verbose:
        print("[Camera] 已同步OpenCV %s" % label)


def apply_camera_profile(device, cap, controls, verbose=False, label="摄像头参数"):
    apply_camera_controls(device, controls, verbose, label)
    apply_opencv_camera_controls(cap, controls, verbose, label)


@contextmanager
def suppress_stdout():
    """临时抑制 stdout 输出 (屏蔽 img_err 模块的内部 print)"""
    old_stdout = sys.stdout
    sys.stdout = _DEVNULL
    try:
        yield
    finally:
        sys.stdout = old_stdout


# ---- 工作空间路径 ----
# 默认值沿用讯飞 ucar 教学车的目录结构；换机器时用环境变量覆盖即可，
# 不要把路径改回源码里 (详见 README「配置」一节)。
UCAR_HOME = os.path.expanduser(os.environ.get("UCAR_HOME", "/home/ucar"))
TRAFFIC_YOLO_ROOT = os.environ.get(
    "TRAFFIC_YOLO_ROOT", os.path.join(UCAR_HOME, "yolov5-v1.0"))
TRAFFIC_MEQ_ROOT = os.environ.get(
    "TRAFFIC_MEQ_ROOT", os.path.join(UCAR_HOME, "ucar4_ws/src/meq"))
TRAFFIC_WEIGHTS_DEFAULT = os.environ.get(
    "TRAFFIC_WEIGHTS",
    os.path.join(TRAFFIC_YOLO_ROOT, "weights/best_traffic_v5_compat.pt"))
TRAFFIC_CLASSES = {
    0: "left",
    1: "red",
    2: "right",
    3: "straight",
}
# 红绿灯「双层判定」的开关。
# 第一层：YOLOv5 输出 4 类（left/red/right/straight）。
# 第二层：左/右箭头再用「白箭头几何」兜底 —— 裁出检测框，HSV 取高亮低饱和像素，
#         按三宫格分布判断箭头朝向。灯面反光、远处小目标时，几何往往比模型稳。
#   True（旧版行为）：模型和几何都是 left/right 时，以几何为准。
#   False（比赛最终版行为）：几何只打印不覆盖，日志里是 geom=log_only，
#                            避免反光把模型的正确结果带偏。
TRAFFIC_GEOM_OVERRIDE = os.environ.get(
    "TRAFFIC_GEOM_OVERRIDE", "0").strip().lower() in ("1", "true", "yes", "on")
TRAFFIC_TO_MODE = {
    "left": 0,
    "straight": 1,
    "right": 2,
}
TRAFFIC_VOICE_TEXT = {
    "left": "左转",
    "straight": "直行",
    "right": "右转",
}
TASK5_DONE_SPEECH = "任务完成"

# Post-parking navigation fallback goals.
# Fill later with goal.py-style points: [x, y, z, ox, oy, oz, ow].
# 0 = left loop, 1 = straight, 2 = right loop.
POST_PARK_NAV_GOALS = {
    0: [2.368, -5.454, 0.0, 0.0, 0.0, -0.712, 0.703],
    1: [2.400, -5.515, 0.0, 0.0, 0.0, -0.024, 1.000],
    2: [-1.973, -5.475, 0.0, 0.0, 0.0, -0.711, 0.703],
}
POST_PARK_NAV_POSITION_TOLERANCE = 0.35
POST_PARK_NAV_YAW_TOLERANCE = math.radians(25.0)
POST_PARK_NAV_TIMEOUT = 60.0
POST_PARK_NAV_ENABLED = False
BOOT_NAV_POSITION_TOLERANCE = 0.05


def speak(text):
    if text is None:
        text = ''
    if isinstance(text, bytes):
        text = text.decode('utf-8', 'ignore')
    elif not isinstance(text, str):
        text = str(text)
    rospy.loginfo("[播报] " + text)
    try:
        subprocess.call(["espeak", "-v", "zh", "-s", "130", "-a", "200", "-g", "12", text])
        return True
    except Exception:
        rospy.logwarn("[播报] 失败")
        return False


def voice_broadcast(event, text='', **payload):
    """语音播报接口。

    当前文件负责子任务4/5：
      SUBTASK5_DONE      巡线终点停稳后播报“任务完成”
    """
    print("\n[VOICE_HOOK] event=%s text=%r payload=%s" %
          (event, text, payload))
    return speak(text)


def _quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def norm_ang(angle):
    """Normalize an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _yaw_to_quaternion(yaw):
    """Return a geometry_msgs Quaternion without requiring tf."""
    from geometry_msgs.msg import Quaternion
    return Quaternion(
        x=0.0,
        y=0.0,
        z=math.sin(yaw * 0.5),
        w=math.cos(yaw * 0.5))


class _PoseState(object):
    """Thread-safe latest pose cache for AMCL or odometry."""

    def __init__(self):
        self._lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.stamp = 0.0
        self.valid = False

    def update(self, x, y, yaw):
        with self._lock:
            self.x = x
            self.y = y
            self.yaw = yaw
            self.stamp = time.time()
            self.valid = True

    def get(self):
        with self._lock:
            return self.x, self.y, self.yaw, self.stamp, self.valid


def _amcl_callback(msg, pose_state):
    p = msg.pose.pose.position
    pose_state.update(p.x, p.y, _quaternion_to_yaw(msg.pose.pose.orientation))


def _odom_callback(msg, pose_state):
    p = msg.pose.pose.position
    pose_state.update(p.x, p.y, _quaternion_to_yaw(msg.pose.pose.orientation))


class _FrontRangeState(object):
    """Thread-safe front LaserScan distance cache."""

    def __init__(self):
        self._lock = threading.Lock()
        self.distance_m = None
        self.stamp = 0.0

    def update(self, distance_m):
        with self._lock:
            self.distance_m = distance_m
            self.stamp = time.time()

    def clear(self):
        with self._lock:
            self.distance_m = None
            self.stamp = 0.0

    def get(self):
        with self._lock:
            return self.distance_m, self.stamp


def _scan_callback(msg, front_range_state):
    """Cache the nearest valid obstacle in the front sector."""
    front_sector = math.radians(10.0)
    best = None
    angle = msg.angle_min

    for distance in msg.ranges:
        if abs(angle) <= front_sector:
            if (distance is not None and
                    not math.isnan(distance) and
                    not math.isinf(distance) and
                    distance >= msg.range_min and
                    distance <= msg.range_max):
                if best is None or distance < best:
                    best = distance
        angle += msg.angle_increment

    if best is not None:
        front_range_state.update(best)


def publish_goal(goal_pub, x, y, yaw):
    goal = PoseStamped()
    goal.header.stamp = rospy.Time.now()
    goal.header.frame_id = "map"
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.position.z = 0.0
    goal.pose.orientation = _yaw_to_quaternion(yaw)
    goal_pub.publish(goal)


def cancel_move_base(cancel_pub):
    try:
        cancel_pub.publish(GoalID())
    except Exception as e:
        print("[NAV] 取消 move_base 失败: %s" % e)

def clear_move_base_costmaps(label="NAV"):
    try:
        rospy.wait_for_service('/move_base/clear_costmaps',
                               timeout=rospy.Duration(2.0))
        rospy.ServiceProxy('/move_base/clear_costmaps', Empty)()
        print("[%s] clear_costmaps done" % label)
        return True
    except Exception as e:
        print("[%s] clear_costmaps skipped/failed: %s" % (label, e))
        return False

def publish_boot_initialpose(initialpose_pub, x, y, yaw,
                             label="boot-handoff", settle_s=1.0):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation = _yaw_to_quaternion(yaw)
    msg.pose.covariance[0] = 0.04
    msg.pose.covariance[7] = 0.04
    msg.pose.covariance[35] = math.radians(8.0) ** 2
    print("[BOOT_INIT][SEND] %s pose=(%.2f,%.2f,%.0fdeg) settle=%.1fs" %
          (label, x, y, math.degrees(yaw), settle_s))
    for _ in range(5):
        initialpose_pub.publish(msg)
        rospy.sleep(0.05)
    if settle_s > 0:
        rospy.sleep(settle_s)


def navigate_to_point(goal_pub, cancel_pub, pose_state, pub_vel,
                      x, y, yaw, timeout_s=120.0,
                      position_tolerance=0.30,
                      yaw_tolerance=math.radians(15.0),
                      control_state=None,
                      nav_label="NAV",
                      timeout_message="navigation timeout"):
    """Send one map goal and require fresh AMCL pose to be stable before continuing."""
    print("\n[NAV] 目标点=(%.2f, %.2f), 目标朝向=%.0fdeg" %
          (x, y, math.degrees(yaw)))

    wait_deadline = time.time() + 8.0
    while not rospy.is_shutdown() and time.time() < wait_deadline:
        try:
            if goal_pub.get_num_connections() > 0:
                break
        except Exception:
            break
        time.sleep(0.1)

    publish_goal(goal_pub, x, y, yaw)
    last_publish = time.time()
    deadline = time.time() + timeout_s
    stable_count = 0
    last_log = 0.0

    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state is not None and control_state.get("quit"):
            cancel_move_base(cancel_pub)
            publish_stop(pub_vel, count=8, hz=25)
            return False
        px, py, pyaw, stamp, valid = pose_state.get()
        age = time.time() - stamp if valid else float("inf")

        if valid and age < 2.0:
            distance = math.hypot(x - px, y - py)
            yaw_error = abs(norm_ang(yaw - pyaw))
            if distance <= position_tolerance and yaw_error <= yaw_tolerance:
                stable_count += 1
            else:
                stable_count = 0

            if time.time() - last_log > 1.5:
                print("[NAV] car=(%.2f,%.2f) dist=%.2fm yaw_err=%.1fdeg stable=%d/3" %
                      (px, py, distance, math.degrees(yaw_error), stable_count))
                last_log = time.time()

            if stable_count >= 3:
                cancel_move_base(cancel_pub)
                publish_stop(pub_vel, count=8, hz=25)
                print("[NAV] 导航点到达并稳定，已取消 move_base")
                return True
        else:
            if time.time() - last_log > 1.5:
                print("[NAV] 等待新鲜 AMCL 位姿...")
                last_log = time.time()

        # A latched goal is normally enough, but periodic republishing helps
        # when move_base starts after this node.
        if time.time() - last_publish >= 2.0:
            publish_goal(goal_pub, x, y, yaw)
            last_publish = time.time()

        time.sleep(0.05)

    cancel_move_base(cancel_pub)
    publish_stop(pub_vel, count=8, hz=25)
    print("[NAV] 导航超时，未进入红绿灯识别")
    return False


def navigate_to_point_named(goal_pub, cancel_pub, pose_state, pub_vel,
                            x, y, yaw, nav_label,
                            timeout_s=120.0,
                            position_tolerance=0.30,
                            yaw_tolerance=math.radians(15.0),
                            control_state=None):
    print("\n[%s] target=(%.2f, %.2f), target_yaw=%.0fdeg" %
          (nav_label, x, y, math.degrees(yaw)))

    wait_deadline = time.time() + 8.0
    while not rospy.is_shutdown() and time.time() < wait_deadline:
        try:
            if goal_pub.get_num_connections() > 0:
                break
        except Exception:
            break
        time.sleep(0.1)

    publish_goal(goal_pub, x, y, yaw)
    last_publish = time.time()
    deadline = time.time() + timeout_s
    stable_count = 0
    last_log = 0.0

    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state is not None and control_state.get("quit"):
            cancel_move_base(cancel_pub)
            publish_stop(pub_vel, count=8, hz=25)
            return False

        px, py, pyaw, stamp, valid = pose_state.get()
        age = time.time() - stamp if valid else float("inf")

        if valid and age < 2.0:
            distance = math.hypot(x - px, y - py)
            yaw_error = abs(norm_ang(yaw - pyaw))
            if distance <= position_tolerance and yaw_error <= yaw_tolerance:
                stable_count += 1
            else:
                stable_count = 0

            if time.time() - last_log > 1.5:
                print("[%s] car=(%.2f,%.2f) dist=%.2fm yaw_err=%.1fdeg stable=%d/3" %
                      (nav_label, px, py, distance,
                       math.degrees(yaw_error), stable_count))
                last_log = time.time()

            if stable_count >= 3:
                cancel_move_base(cancel_pub)
                publish_stop(pub_vel, count=8, hz=25)
                print("[%s] goal reached and stable, car=(%.2f,%.2f) dist=%.2fm yaw_err=%.1fdeg, move_base canceled" %
                      (nav_label, px, py, distance, math.degrees(yaw_error)))
                return True
        elif time.time() - last_log > 1.5:
            print("[%s] waiting for fresh AMCL pose..." % nav_label)
            last_log = time.time()

        if time.time() - last_publish >= 2.0:
            publish_goal(goal_pub, x, y, yaw)
            last_publish = time.time()

        time.sleep(0.05)

    cancel_move_base(cancel_pub)
    publish_stop(pub_vel, count=8, hz=25)
    print("[%s] navigation timeout" % nav_label)
    return False


def correct_yaw_to(pub_vel, pose_state, target_yaw, label="BOOT_YAW",
                   tolerance_deg=5.0, timeout_s=6.0, control_state=None):
    """Use current AMCL yaw and cmd_vel to actively turn to the requested yaw."""
    tolerance = math.radians(tolerance_deg)
    deadline = time.time() + timeout_s
    last_log = 0.0
    rate = rospy.Rate(20)

    print("[%s] adjust current yaw to %.0fdeg, tol=%.1fdeg" %
          (label, math.degrees(target_yaw), tolerance_deg))
    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state is not None and control_state.get("quit"):
            publish_stop(pub_vel, count=8, hz=25)
            return False

        _, _, current_yaw, stamp, valid = pose_state.get()
        age = time.time() - stamp if valid else float("inf")
        if not valid or age >= 1.0:
            if time.time() - last_log > 0.5:
                print("[%s] waiting for fresh AMCL yaw..." % label)
                last_log = time.time()
            rate.sleep()
            continue

        error = norm_ang(target_yaw - current_yaw)
        if abs(error) <= tolerance:
            publish_stop(pub_vel, count=8, hz=25)
            print("[%s] yaw ok err=%.1fdeg" %
                  (label, math.degrees(abs(error))))
            return True

        twist = Twist()
        speed = max(0.10, min(0.35, abs(error) * 1.1))
        twist.angular.z = speed if error > 0 else -speed
        pub_vel.publish(twist)
        if time.time() - last_log > 0.5:
            print("[%s] yaw_err=%.1fdeg cmd_z=%.2f" %
                  (label, math.degrees(error), twist.angular.z))
            last_log = time.time()
        rate.sleep()

    publish_stop(pub_vel, count=10, hz=25)
    print("[%s][WARN] yaw adjust timeout" % label)
    return False


def _post_park_goal_to_xy_yaw(point):
    if point is None:
        return None
    if len(point) >= 7:
        x = float(point[0])
        y = float(point[1])
        ox = float(point[3])
        oy = float(point[4])
        oz = float(point[5])
        ow = float(point[6])
        yaw = math.atan2(
            2.0 * (ow * oz + ox * oy),
            1.0 - 2.0 * (oy * oy + oz * oz))
        return x, y, yaw
    if len(point) >= 3:
        return float(point[0]), float(point[1]), math.radians(float(point[2]))
    return None


def post_park_navigation_fallback(route_mode, goal_pub, cancel_pub, pose_state,
                                  pub_vel, control_state=None):
    point = POST_PARK_NAV_GOALS.get(route_mode)
    target = _post_park_goal_to_xy_yaw(point)
    if target is None:
        print("[POST_PARK_NAV] mode=%s fallback goal not configured, skip" %
              route_mode)
        return True

    x, y, yaw = target
    px, py, pyaw, stamp, valid = pose_state.get()
    age = time.time() - stamp if valid else float("inf")
    need_fallback = True

    if valid and age < 2.0:
        distance = math.hypot(x - px, y - py)
        yaw_error = abs(norm_ang(yaw - pyaw))
        need_fallback = (
            distance > POST_PARK_NAV_POSITION_TOLERANCE or
            yaw_error > POST_PARK_NAV_YAW_TOLERANCE)
        print("[POST_PARK_NAV] car=(%.2f,%.2f) target=(%.2f,%.2f) dist=%.2fm yaw_err=%.1fdeg" %
              (px, py, x, y, distance, math.degrees(yaw_error)))
    else:
        print("[POST_PARK_NAV] AMCL pose is stale/missing, use fallback navigation")

    if not need_fallback:
        print("[POST_PARK_NAV] final pose is within tolerance, no fallback")
        return True

    print("[POST_PARK_NAV] final pose outside tolerance, navigate to fallback goal")
    return navigate_to_point_named(
        goal_pub, cancel_pub, pose_state, pub_vel,
        x, y, yaw, "POST_PARK_NAV",
        timeout_s=POST_PARK_NAV_TIMEOUT,
        position_tolerance=POST_PARK_NAV_POSITION_TOLERANCE,
        yaw_tolerance=POST_PARK_NAV_YAW_TOLERANCE,
        control_state=control_state)


def _letterbox_square(img, size=320, color=114):
    shape = img.shape[:2]
    ratio = min(float(size) / shape[0], float(size) / shape[1])
    new_size = (int(round(shape[1] * ratio)),
                int(round(shape[0] * ratio)))
    resized = cv2.resize(img, new_size, interpolation=cv2.INTER_LINEAR)
    dw = (size - new_size[0]) // 2
    dh = (size - new_size[1]) // 2
    return cv2.copyMakeBorder(
        resized,
        dh, dh + (size - new_size[1]) % 2,
        dw, dw + (size - new_size[0]) % 2,
        cv2.BORDER_CONSTANT,
        value=(color, color, color))


class TrafficDetector(object):
    """Traffic-light detector using the same camera object as LineFollower."""

    def __init__(self, weights, imgsz=320, conf=0.50, debug=False,
                 flip=True, show_window=True, display_flip=None):
        self.imgsz = imgsz
        self.conf = conf
        self.debug = debug
        self.flip = flip
        self.show_window = show_window
        self.display_flip = False if display_flip is None else display_flip

        if TRAFFIC_YOLO_ROOT not in sys.path:
            sys.path.insert(0, TRAFFIC_YOLO_ROOT)
        if TRAFFIC_MEQ_ROOT not in sys.path:
            sys.path.insert(0, TRAFFIC_MEQ_ROOT)

        print("[TRAFFIC] 加载模型...")
        import numpy as np
        import torch
        from utils import torch_utils
        from utils.utils import non_max_suppression, scale_coords

        self.np = np
        self.torch = torch
        self.non_max_suppression = non_max_suppression
        self.scale_coords = scale_coords
        self.device = torch_utils.select_device("")
        checkpoint = torch.load(weights, map_location=self.device)
        self.model = checkpoint["model"].float().eval().to(self.device)
        self.model(torch.zeros(
            (1, 3, self.imgsz, self.imgsz), device=self.device))
        print("[TRAFFIC] 模型就绪 device=%s conf=%.2f" %
              (self.device, self.conf))
        print("[TRAFFIC] flip=%s geom=%s" % (
            self.flip, "override" if TRAFFIC_GEOM_OVERRIDE else "log_only"))
        if self.show_window:
            cv2.namedWindow("Traffic", cv2.WINDOW_NORMAL)

    def arrow_geom_label(self, crop):
        """Check the white arrow direction inside a detected traffic sign box."""
        if crop is None or crop.size == 0:
            return None, 0.0
        h, w = crop.shape[:2]
        if h < 12 or w < 12:
            return None, 0.0

        y0 = max(0, int(h * 0.12))
        y1 = min(h, int(h * 0.88))
        x0 = max(0, int(w * 0.12))
        x1 = min(w, int(w * 0.88))
        crop = crop[y0:y1, x0:x1]
        h, w = crop.shape[:2]
        if h < 10 or w < 10:
            return None, 0.0

        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 0, 120), (180, 110, 255))
        kernel = self.np.ones((3, 3), self.np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        ys, xs = self.np.where(mask > 0)
        if len(xs) < 25:
            return None, 0.0

        left = self.np.count_nonzero(mask[:, :w//3])
        right = self.np.count_nonzero(mask[:, 2*w//3:])
        top = self.np.count_nonzero(mask[:h//3, :])
        bottom = self.np.count_nonzero(mask[2*h//3:, :])

        lr_score = (right - left) / max(1.0, float(left + right))
        tb_score = (top - bottom) / max(1.0, float(top + bottom))
        if abs(lr_score) > 0.12 and abs(lr_score) > abs(tb_score) * 0.75:
            return ("right" if lr_score > 0 else "left"), abs(lr_score)

        cx = float(xs.mean()) / max(1.0, float(w))
        if cx < 0.44:
            return "left", 0.44 - cx
        if cx > 0.56:
            return "right", cx - 0.56
        return None, 0.0

    def infer(self, frame):
        # flip=True 时，模型输入和窗口显示都与现实方向一致。
        # 现场已确认原始相机是镜像的，因此默认启用 flip。
        view = cv2.flip(frame, 1) if self.flip else frame
        input_img = _letterbox_square(view, self.imgsz)
        input_img = input_img[:, :, ::-1].transpose(2, 0, 1)
        input_img = self.np.ascontiguousarray(input_img)
        input_tensor = self.torch.from_numpy(input_img).float().to(self.device)
        input_tensor /= 255.0
        input_tensor = input_tensor.unsqueeze(0)

        with self.torch.no_grad():
            prediction = self.model(input_tensor)[0]
            prediction = self.non_max_suppression(
                prediction, self.conf, 0.45)

        detections = []
        if prediction[0] is not None and len(prediction[0]):
            det = prediction[0].clone()
            det[:, :4] = self.scale_coords(
                input_tensor.shape[2:], det[:, :4], view.shape).round()
            for row in det.cpu().numpy():
                xy = row[:4]
                confidence = row[4]
                class_id = int(row[5])
                model_label = TRAFFIC_CLASSES.get(class_id)
                if model_label is None:
                    continue
                x1, y1, x2, y2 = [int(v) for v in xy]
                crop = view[max(0, y1):max(0, y2), max(0, x1):max(0, x2)]
                geom_label, geom_score = self.arrow_geom_label(crop)
                final_label = model_label
                if (TRAFFIC_GEOM_OVERRIDE
                        and model_label in ("left", "right")
                        and geom_label in ("left", "right")):
                    final_label = geom_label
                detections.append((final_label, float(confidence),
                                   (x1, y1, x2, y2),
                                   model_label, geom_label, geom_score, class_id))

        detections.sort(key=lambda item: item[1], reverse=True)
        best = detections[0] if detections else (
            None, 0.0, None, None, None, 0.0, None)

        if self.show_window:
            display = cv2.flip(view, 1) if self.display_flip else view.copy()
            for label, confidence, box, model_label, geom_label, geom_score, class_id in detections:
                x1, y1, x2, y2 = box
                color = (0, 255, 255) if label == "red" else (0, 255, 0)
                cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
                text = "cls%d:%s final:%s %.2f" % (
                    class_id, model_label, label, confidence)
                if geom_label:
                    text += " geom:%s" % geom_label
                cv2.putText(display, text,
                            (x1, max(15, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            cv2.imshow("Traffic", display)
            key = cv2.waitKey(1) & 0xff
            if key == ord("q"):
                return best[0], best[1], True

        return best[0], best[1], False


def detect_traffic_route(detector, cap, control_state,
                         confirm_frames=2, timeout_s=120.0,
                         debug=False, detect_rounds=2):
    """Return (line_mode, traffic_label), or (None, None) on failure."""
    print("\n[TRAFFIC] 开始识别：red继续等待，left/straight/right连续确认后决定路线")
    last_label = None
    same_count = 0
    detect_rounds = max(1, int(detect_rounds))
    confirmed_rounds = 0
    first_route_label = None
    waiting_for_cycle_clear = False
    cycle_clear_count = 0
    start_time = time.time()
    deadline = time.time() + timeout_s
    last_log = 0.0

    def show_progress(label, confidence, count):
        width = 24
        elapsed = time.time() - start_time
        ratio = max(0.0, min(1.0, elapsed / max(timeout_s, 0.1)))
        filled = int(width * ratio)
        bar = "#" * filled + "-" * (width - filled)
        shown = label if label is not None else "none"
        sys.stdout.write(
            "\r[TRAFFIC] [%s] %3d%% t=%4.1fs/%4.1fs label=%s c=%.2f confirm=%d/%d" %
            (bar, int(ratio * 100), elapsed, timeout_s, shown,
             confidence, count, confirm_frames))
        sys.stdout.flush()

    # Drop frames accumulated during navigation/cancel so the first inference
    # is not based on an old image.
    for _ in range(5):
        cap.read()

    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state.get("quit"):
            return None, None
        manual_mode = control_state.get("manual_mode")
        if manual_mode is not None:
            label = {0: "left", 1: "straight", 2: "right"}[manual_mode]
            print("[TRAFFIC] 使用键盘覆盖路线: %s" % label)
            return manual_mode, label

        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue

        label, confidence, quit_by_window = detector.infer(frame)
        if quit_by_window:
            control_state["quit"] = True
            print("")
            return None, None

        if waiting_for_cycle_clear:
            # Require the signal to leave the route state before counting
            # another route detection as a new light cycle.
            if label in TRAFFIC_TO_MODE:
                last_label = None
                same_count = 0
                cycle_clear_count = 0
                if time.time() - last_log > 1.0:
                    show_progress(label, confidence, 0)
                    last_log = time.time()
                time.sleep(0.01)
                continue

            cycle_clear_count += 1
            last_label = None
            same_count = 0
            if time.time() - last_log > 1.0:
                show_progress(label, confidence, 0)
                last_log = time.time()
            if cycle_clear_count >= confirm_frames:
                waiting_for_cycle_clear = False
                cycle_clear_count = 0
                print("\n[TRAFFIC] 第%d轮灯态已变化，开始第%d轮识别" %
                      (confirmed_rounds, confirmed_rounds + 1))
            time.sleep(0.01)
            continue

        if label in TRAFFIC_TO_MODE:
            if label == last_label:
                same_count += 1
            else:
                last_label = label
                same_count = 1
            if time.time() - last_log > 0.25:
                show_progress(label, confidence, same_count)
                last_log = time.time()
            if same_count >= confirm_frames:
                if confirmed_rounds == 0:
                    first_route_label = label
                    confirmed_rounds = 1
                elif label != first_route_label:
                    print("\n[TRAFFIC] 第%d轮方向不一致 first=%s current=%s -> 重新开始第一轮" %
                          (confirmed_rounds + 1, first_route_label, label))
                    first_route_label = label
                    confirmed_rounds = 1
                else:
                    confirmed_rounds += 1

                last_label = None
                same_count = 0
                if confirmed_rounds >= detect_rounds:
                    print("")
                    print("[TRAFFIC] 第%d轮识别确认方向=%s/%s -> 允许前进" %
                          (confirmed_rounds,
                           label,
                           TRAFFIC_VOICE_TEXT.get(label, label)))
                    return TRAFFIC_TO_MODE[label], label

                waiting_for_cycle_clear = True
                cycle_clear_count = 0
                print("\n[TRAFFIC] 第%d轮识别确认方向=%s/%s，仅记录不前进；等待灯态切换" %
                      (confirmed_rounds,
                       label,
                       TRAFFIC_VOICE_TEXT.get(label, label)))
        elif label == "red":
            last_label = None
            same_count = 0
            if time.time() - last_log > 1.0:
                show_progress(label, confidence, same_count)
                last_log = time.time()
        else:
            last_label = None
            same_count = 0
            if time.time() - last_log > 1.0:
                show_progress(label, confidence, same_count)
                last_log = time.time()

        time.sleep(0.01)

    print("")
    print("[TRAFFIC] 识别超时，未得到有效方向")
    return None, None


def advance_forward(pub_vel, odom_state, distance_m=0.15,
                     speed=0.10, timeout_s=5.0, control_state=None):
    """Move forward in base_link by odometry distance, with a time fallback."""
    if distance_m <= 0.0:
        return (not rospy.is_shutdown() and
                not (control_state is not None and control_state.get("quit")))

    start_x, start_y, _, start_stamp, start_valid = odom_state.get()
    start_time = time.time()
    wait_deadline = start_time + 1.0

    while not start_valid and time.time() < wait_deadline:
        time.sleep(0.05)
        start_x, start_y, _, start_stamp, start_valid = odom_state.get()

    use_odom = start_valid and (time.time() - start_stamp < 1.0)
    print("\n[TRAFFIC] 方向已确定，前进 %.2fm (%s)" %
          (distance_m, "odom" if use_odom else "time fallback"))

    rate = rospy.Rate(30)
    motion_start = time.time()
    deadline = time.time() + timeout_s
    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state is not None and control_state.get("quit"):
            break
        if use_odom:
            x, y, _, _, valid = odom_state.get()
            if valid:
                traveled = math.hypot(x - start_x, y - start_y)
                if traveled >= distance_m:
                    break
        elif time.time() - motion_start >= distance_m / max(speed, 0.01):
            break

        twist = Twist()
        twist.linear.x = speed
        pub_vel.publish(twist)
        rate.sleep()

    publish_stop(pub_vel, count=12, hz=30)
    print("[TRAFFIC] 前进 %.0fcm 完成，准备转向/进入巡线" %
          (distance_m * 100.0))
    return (not rospy.is_shutdown() and
            not (control_state is not None and control_state.get("quit")))


def turn_relative(pub_vel, odom_state, angle_rad, speed=0.35,
                  tolerance=0.05, timeout_s=6.0, control_state=None):
    """Turn by relative odom yaw; fall back to timed turn if odom is absent."""
    if abs(angle_rad) < 1e-3:
        print("[TRAFFIC] 直行路线，不做入线前转向")
        return True

    _, _, start_yaw, start_stamp, start_valid = odom_state.get()
    start_time = time.time()
    wait_deadline = start_time + 1.0

    while not start_valid and time.time() < wait_deadline:
        time.sleep(0.05)
        _, _, start_yaw, start_stamp, start_valid = odom_state.get()

    use_odom = start_valid and (time.time() - start_stamp < 1.0)
    target_yaw = norm_ang(start_yaw + angle_rad)
    turn_name = "左转" if angle_rad > 0.0 else "右转"
    print("[TRAFFIC] %s %.0fdeg (%s)" %
          (turn_name, abs(math.degrees(angle_rad)),
           "odom" if use_odom else "time fallback"))

    rate = rospy.Rate(30)
    motion_start = time.time()
    deadline = time.time() + timeout_s
    direction = 1.0 if angle_rad > 0.0 else -1.0
    duration = abs(angle_rad) / max(speed, 0.01)

    while not rospy.is_shutdown() and time.time() < deadline:
        if control_state is not None and control_state.get("quit"):
            break

        if use_odom:
            _, _, yaw, stamp, valid = odom_state.get()
            if valid and time.time() - stamp < 1.0:
                err = norm_ang(target_yaw - yaw)
                if abs(err) <= tolerance:
                    break
                direction = 1.0 if err > 0.0 else -1.0
                cmd_z = min(speed, max(0.16, abs(err) * 1.2))
            else:
                cmd_z = speed
        else:
            if time.time() - motion_start >= duration:
                break
            cmd_z = speed

        twist = Twist()
        twist.angular.z = direction * cmd_z
        pub_vel.publish(twist)
        rate.sleep()

    publish_stop(pub_vel, count=12, hz=30)
    print("[TRAFFIC] %s %.0fdeg 完成，准备进入巡线" %
          (turn_name, abs(math.degrees(angle_rad))))
    return (not rospy.is_shutdown() and
            not (control_state is not None and control_state.get("quit")))


class LineFollower:
    """视觉巡线控制器 —— 手动切换 左环/直行/右环"""

    MODE_LEFT_LOOP  = 0   # 左环岛
    MODE_STRAIGHT   = 1   # 直行巡线
    MODE_RIGHT_LOOP = 2   # 右环岛

    MODE_NAMES = {0: "左环岛", 1: "直行巡线", 2: "右环岛"}

    # ---- 环岛参数 ----
    LOOP_RING_TIMEOUT_SECONDS = 30.0
    LOOP_TURN_TOLERANCE  = 0.05  # 转向到位容差 rad
    LOOP_TURN_45         = math.pi / 4.0   # 45° = π/4 (直行第一次用)
    START_RAMP_FRAMES    = 8     # 起步缓坡帧数

    # =====================================================================
    # 【比赛前停车现场调参区 - 环岛】
    # 只改这里即可。左/右环进入出环阶段后，停车主要由 *_EXIT_SECONDS 控制。
    # 秒数调大 = 出环直行更远；秒数调小 = 更早停车。
    # 触发点参数调小 = 更早进入出环停车段；调大 = 更晚进入。
    # 当前策略：满足最小巡线帧数后，左环检测到777/右环检测到666首帧就进入出环直行。
    # =====================================================================
    LOOP_EXIT_FLAG_MIN_CYCLES = 110        # 左环允许777提前出环的最小帧数；调小=左环更早出环
    LOOP_EXIT_FLAG_CONFIRM_FRAMES = 1      # 左环777/右环666确认帧数；1=识别首帧立即出环，增大=更稳但更晚
    RIGHT_LOOP_EXIT_FLAG_MIN_CYCLES = 105   # 右环允许666提前出环的最小帧数；调小=右环更早吃到666
    LEFT_LOOP_EXIT_SECONDS = 5.25          # 左环出环硬编码直行时间；调大=停得更靠外/更远
    RIGHT_LOOP_EXIT_SECONDS = 5.55         # 右环出环硬编码直行时间；调大=停得更靠外/更远
    LEFT_LOOP_EXIT_CYCLES = 38             # 仅用于左环出环进度日志显示，不控制停车距离
    # =====================================================================
    # 【比赛前停车现场调参区结束 - 环岛】
    # =====================================================================


    # 环中巡线横向偏置：仅影响对应环岛的PID纠偏，不影响出环检测、出环直行或停车。
    # 偏置更负 = 额外右打，车身更靠右；偏置更正 = 额外左打，车身更靠左。
    LEFT_LOOP_ERR_BIAS = -1.0   # 左环环中纠偏偏置
    RIGHT_LOOP_ERR_BIAS = -6.0  # 右环环中横向偏置；更负=车更靠右，避免压左线
    LEFT_LOOP_PID_ANGULAR_LIMIT = 0.24
    RIGHT_LOOP_PID_ANGULAR_LIMIT = 0.24

    FRONT_FORCE_STOP_DISTANCE = 0.40
    FRONT_FORCE_STOP_MAX_AGE = 0.6
    LOOP_LIDAR_ARM_DISTANCE = 0.00

    # =====================================================================
    # 【新增挡板避障调参区】
    # 1. 这是“临时避障”，不要和 check_front_force_stop() 的“终点停车”混用。
    # 2. ROS Twist 约定：linear.y > 0 向左平移，linear.y < 0 向右平移。
    # 3. 当前路线：
    #    左环：右平移 -> 右转 -> 直行越障 -> 左平移回赛道
    #    直行：左平移 -> 直行越障 -> 右平移回赛道
    #    右环：左平移 -> 左转 -> 直行越障 -> 右平移回赛道
    # =====================================================================
    OBSTACLE_AVOID_ENABLED = True
    OBSTACLE_TRIGGER_DISTANCE = 0.45
    OBSTACLE_SCAN_MAX_AGE = 0.6
    OBSTACLE_CONFIRM_FRAMES = 3
    OBSTACLE_AVOID_MAX_COUNT = 1
    OBSTACLE_STOP_SECONDS = 0.25
    OBSTACLE_SHIFT_SECONDS = 6.40
    OBSTACLE_FORWARD_SECONDS = 6.00
    OBSTACLE_SIDE_SPEED = 0.08
    OBSTACLE_FORWARD_SPEED = 0.10
    LOOP_OBSTACLE_TURN_SECONDS = 2.00
    LOOP_OBSTACLE_TURN_SPEED = 0.25
    LOOP_OBSTACLE_TIMER_DISCOUNT_SECONDS = 5.0

    # Straight-only obstacle tuning. Does not affect left/right loop avoidance.
    STRAIGHT_OBSTACLE_TRIGGER_DISTANCE = 0.40
    STRAIGHT_OBSTACLE_SCAN_MAX_AGE = 0.6
    STRAIGHT_OBSTACLE_CONFIRM_FRAMES = 3
    STRAIGHT_OBSTACLE_SHIFT_SECONDS = 6.50
    STRAIGHT_OBSTACLE_RETURN_SHIFT_SECONDS = 7.20
    STRAIGHT_OBSTACLE_FORWARD_SECONDS = 5.80
    STRAIGHT_OBSTACLE_SIDE_SPEED = 0.08
    STRAIGHT_OBSTACLE_FORWARD_SPEED = 0.10

    AVOID_SHIFT_Y_LEFT = 1.0
    AVOID_SHIFT_Y_RIGHT = -1.0
    AVOID_TURN_Z_LEFT = 1.0
    AVOID_TURN_Z_RIGHT = -1.0
    LEFT_LOOP_AVOID_SHIFT_Y_SIGN = AVOID_SHIFT_Y_RIGHT
    STRAIGHT_AVOID_SHIFT_Y_SIGN = AVOID_SHIFT_Y_LEFT
    RIGHT_LOOP_AVOID_SHIFT_Y_SIGN = AVOID_SHIFT_Y_LEFT
    LEFT_LOOP_AVOID_TURN_Z_SIGN = AVOID_TURN_Z_RIGHT
    STRAIGHT_AVOID_TURN_Z_SIGN = 0.0
    RIGHT_LOOP_AVOID_TURN_Z_SIGN = AVOID_TURN_Z_LEFT
    # =====================================================================
    # 【新增挡板避障调参区结束】
    # =====================================================================

    def __init__(self, cap, img_err_module, verbose=False,
                 front_range_state=None):
        """
        cap              - cv2.VideoCapture 实例
        img_err_module   - img_err_new 模块 (提供 get_err 方法)
        verbose          - True=显示摄像头窗口和详细日志
        """
        self.cap = cap
        self.img_err = img_err_module
        self.verbose = verbose
        self.front_range_state = front_range_state

        # ---- 当前模式 (默认直行) ----
        self.mode = self.MODE_STRAIGHT

        # ---- PID 参数 ----
        self.kp = 0.001
        self.kd = 0.01

        # ---- ERR 低通滤波 (抗抽搐) ----
        self._err_filtered = 0.0
        self._err_alpha = 0.3  # 滤波系数 (0~1, 越小越平滑)

        # ---- 巡线状态 ----
        self.ERR = 0.0
        self.last_ERR = 0.0
        self.huan_start_flag_now = 0   # 0=前半段(小转角), 1=后半段(大转角)

        # ---- 环岛状态机 ----
        self._loop_stage = 0        # 0=入环, 1=环中, 2=出环
        self._loop_entry_cnt = 0    # 入环步数
        self._loop_ring_start_ts = 0.0
        self._stage_distance_m = 0.0
        self._last_distance_ts = None
        self._turn_start_yaw = 0.0  # 转弯起始 yaw
        self._route_flag = 3        # 传给 img_err 的路口模式
        self._park_confirm_cnt = 0  # 停车确认计数
        self._vision_total = 0
        self._right_start_x = 0
        self._left_start_x = 0
        self._left_exit_deadline_ts = 0.0
        self._right_exit_deadline_ts = 0.0
        self._parking_deadline_ts = 0.0
        self._stop_requested = False
        self._final_left_err_filtered = 0.0
        self._final_left_last_err = 0.0
        self._final_yaw_locked = False
        self._task5_done_reported = False
        self._task5_done_reported = False
        self._avoid_active = False
        self._avoid_phase = 0
        self._avoid_start_ts = 0.0
        self._avoid_phase_start_ts = 0.0
        self._avoid_shift_y_sign = 0.0
        self._avoid_turn_z_sign = 0.0
        self._avoid_confirm_cnt = 0
        self._avoid_done_count = 0

        # ---- 速度输出 ----
        self.pid_linear_x = 0.0
        self.pid_linear_y = 0.0
        self.pid_angular_z = 0.0
        self.pid_goal_vel = 0.12
        self._cmd_lock = threading.Lock()

        self._car_yaw_r = 0.0
        self.running = True
        self._mode_confirmed = False   # 等待用户输入模式后再启动控制循环




    # ================================================================
    #  角度工具
    # ================================================================
    @staticmethod
    def _shortest_angle_diff(target, current):
        """返回从 current 到 target 的最短有符号角度差 (正值=左转, 负值=右转)"""
        diff = target - current
        while diff > math.pi:
            diff -= 2.0 * math.pi
        while diff < -math.pi:
            diff += 2.0 * math.pi
        return diff

    # ================================================================
    #  模式切换接口
    # ================================================================
    def set_mode(self, mode):
        """0=左环岛  1=直行巡线  2=右环岛"""
        if mode in (self.MODE_LEFT_LOOP, self.MODE_STRAIGHT, self.MODE_RIGHT_LOOP):
            self.mode = mode
            self._reset_motion_state()
            if self.front_range_state is not None:
                self.front_range_state.clear()
            self._route_flag = {self.MODE_LEFT_LOOP: 0,
                                self.MODE_STRAIGHT: 3,
                                self.MODE_RIGHT_LOOP: 1}[mode]
            self._mode_confirmed = True   # 用户已选择模式，允许启动控制循环
            print("\n>>> 切换到模式: %s <<<" % self.MODE_NAMES[mode])
        else:
            print("\n[错误] 无效模式: %s (仅支持 0=左环/1=直行/2=右环)" % mode)

    def _reset_motion_state(self):
        self._loop_stage = 0
        self._loop_entry_cnt = 0
        self._loop_ring_start_ts = time.time()
        self._stage_distance_m = 0.0
        self._last_distance_ts = None
        self._err_filtered = 0.0
        self.last_ERR = 0.0
        self._park_confirm_cnt = 0
        self._vision_total = 0
        self._right_start_x = 0
        self._left_start_x = 0
        self._left_exit_deadline_ts = 0.0
        self._right_exit_deadline_ts = 0.0
        self._parking_deadline_ts = 0.0
        self._stop_requested = False
        self._final_left_err_filtered = 0.0
        self._final_left_last_err = 0.0
        self._final_yaw_locked = False
        self._avoid_active = False
        self._avoid_phase = 0
        self._avoid_start_ts = 0.0
        self._avoid_phase_start_ts = 0.0
        self._avoid_shift_y_sign = 0.0
        self._avoid_turn_z_sign = 0.0
        self._avoid_confirm_cnt = 0
        self._avoid_done_count = 0

    def _stage_speed(self):
        """起步缓坡，降低入口抽搐。"""
        if self._loop_entry_cnt <= 0:
            return 0.0
        if self._loop_entry_cnt >= self.START_RAMP_FRAMES:
            return self.pid_goal_vel
        start_speed = 0.04
        ratio = float(self._loop_entry_cnt) / float(self.START_RAMP_FRAMES)
        return start_speed + (self.pid_goal_vel - start_speed) * ratio

    def _reset_stage_distance(self):
        self._stage_distance_m = 0.0
        self._last_distance_ts = time.time()

    def _integrate_stage_distance(self):
        """用真实时间积分当前阶段距离，避免视觉帧率波动导致固定帧数距离变长。"""
        now = time.time()
        if self._last_distance_ts is None:
            self._last_distance_ts = now
            return

        dt = now - self._last_distance_ts
        self._last_distance_ts = now
        if dt <= 0.0:
            return

        self._stage_distance_m += max(0.0, self.pid_linear_x) * dt

    def _obstacle_avoid_allowed(self):
        """Return True only in line-following sections, not final parking sections."""
        if not self.OBSTACLE_AVOID_ENABLED:
            return False
        if self.front_range_state is None:
            return False
        if self._avoid_active:
            return True
        if self._avoid_done_count >= self.OBSTACLE_AVOID_MAX_COUNT:
            return False

        # 左/右环：只在环中巡线阶段避障；出环阶段留给终点雷达停车。
        if self.mode in (self.MODE_LEFT_LOOP, self.MODE_RIGHT_LOOP):
            return self._loop_stage == 0

        # 直行：只在两段普通巡线直行中避障；转弯和最后停车段不避障。
        if self.mode == self.MODE_STRAIGHT:
            return self._loop_stage in (1, 3)

        return False

    def _avoid_shift_sign_for_mode(self):
        """ROS Twist y sign: +1 left, -1 right. Keep three routes independent."""
        if self.mode == self.MODE_LEFT_LOOP:
            return self.LEFT_LOOP_AVOID_SHIFT_Y_SIGN
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_AVOID_SHIFT_Y_SIGN
        if self.mode == self.MODE_RIGHT_LOOP:
            return self.RIGHT_LOOP_AVOID_SHIFT_Y_SIGN
        return 0.0

    def _avoid_turn_sign_for_mode(self):
        """ROS Twist angular.z sign: +1 left turn, -1 right turn."""
        if self.mode == self.MODE_LEFT_LOOP:
            return self.LEFT_LOOP_AVOID_TURN_Z_SIGN
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_AVOID_TURN_Z_SIGN
        if self.mode == self.MODE_RIGHT_LOOP:
            return self.RIGHT_LOOP_AVOID_TURN_Z_SIGN
        return 0.0

    def _avoid_direction_label(self, sign):
        return "left" if sign > 0.0 else "right"

    def _avoid_trigger_distance(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_TRIGGER_DISTANCE
        return self.OBSTACLE_TRIGGER_DISTANCE

    def _avoid_scan_max_age(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_SCAN_MAX_AGE
        return self.OBSTACLE_SCAN_MAX_AGE

    def _avoid_confirm_frames(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_CONFIRM_FRAMES
        return self.OBSTACLE_CONFIRM_FRAMES

    def _avoid_shift_seconds(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_SHIFT_SECONDS
        return self.OBSTACLE_SHIFT_SECONDS

    def _avoid_return_shift_seconds(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_RETURN_SHIFT_SECONDS
        return self.OBSTACLE_SHIFT_SECONDS

    def _avoid_forward_seconds(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_FORWARD_SECONDS
        return self.OBSTACLE_FORWARD_SECONDS

    def _avoid_side_speed(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_SIDE_SPEED
        return self.OBSTACLE_SIDE_SPEED

    def _avoid_forward_speed(self):
        if self.mode == self.MODE_STRAIGHT:
            return self.STRAIGHT_OBSTACLE_FORWARD_SPEED
        return self.OBSTACLE_FORWARD_SPEED

    def _check_obstacle_avoid_trigger(self):
        """Detect a temporary obstacle. This must not mark task5 done."""
        if not self._obstacle_avoid_allowed():
            self._avoid_confirm_cnt = 0
            return False

        distance_m, stamp = self.front_range_state.get()
        if distance_m is None:
            self._avoid_confirm_cnt = 0
            return False

        age = time.time() - stamp
        trigger_distance = self._avoid_trigger_distance()
        if (age <= self._avoid_scan_max_age() and
                distance_m <= trigger_distance):
            self._avoid_confirm_cnt += 1
        else:
            self._avoid_confirm_cnt = 0
            return False

        if self._avoid_confirm_cnt < self._avoid_confirm_frames():
            return False

        self._start_obstacle_avoidance(distance_m)
        return True

    def _start_obstacle_avoidance(self, distance_m):
        self._avoid_active = True
        self._avoid_phase = 0
        self._avoid_start_ts = time.time()
        self._avoid_phase_start_ts = time.time()
        self._avoid_shift_y_sign = self._avoid_shift_sign_for_mode()
        self._avoid_turn_z_sign = self._avoid_turn_sign_for_mode()
        self._avoid_confirm_cnt = 0
        self._err_filtered = 0.0
        self.last_ERR = 0.0
        self.set_cmd_vel(0.0, 0.0, 0.0)
        print("\n[避障] 前方 %.2fm <= %.2fm，进入临时避障；路线=%s，先向%s平移" %
              (distance_m, self._avoid_trigger_distance(),
               self.MODE_NAMES.get(self.mode, "unknown"),
               self._avoid_direction_label(self._avoid_shift_y_sign)))

    def _run_obstacle_avoidance(self):
        """Timed mecanum avoidance. Vision PID is disabled until this finishes."""
        if not self._avoid_active:
            return False

        now = time.time()
        elapsed = now - self._avoid_phase_start_ts

        if self._avoid_phase == 0:
            if elapsed < self.OBSTACLE_STOP_SECONDS:
                self.set_cmd_vel(0.0, 0.0, 0.0)
                return True
            self._avoid_phase = 1
            self._avoid_phase_start_ts = now
            elapsed = 0.0
            print("[避障] 阶段1：横移离开原赛道")

        if self._avoid_phase == 1:
            if elapsed < self._avoid_shift_seconds():
                self.set_cmd_vel(
                    0.0,
                    self._avoid_shift_y_sign * self._avoid_side_speed(),
                    0.0)
                return True
            self._avoid_phase = 2
            self._avoid_phase_start_ts = now
            elapsed = 0.0
            if self._avoid_turn_z_sign != 0.0:
                print("[避障] 阶段2：左右环横移后转向")
            else:
                print("[避障] 阶段2：直行模式跳过转向")

        if self._avoid_phase == 2:
            if self._avoid_turn_z_sign != 0.0:
                if elapsed < self.LOOP_OBSTACLE_TURN_SECONDS:
                    self.set_cmd_vel(
                        0.0,
                        0.0,
                        self._avoid_turn_z_sign * self.LOOP_OBSTACLE_TURN_SPEED)
                    return True
                self._avoid_phase = 20
                self._avoid_phase_start_ts = now
                self.set_cmd_vel(0.0, 0.0, 0.0)
                return True
            if elapsed < self._avoid_forward_seconds():
                self.set_cmd_vel(self._avoid_forward_speed(), 0.0, 0.0)
                return True
            self._avoid_phase = 3
            self._avoid_phase_start_ts = now
            elapsed = 0.0
            print("[避障] 阶段3：反向横移回赛道")

        if self._avoid_phase == 20:
            elapsed = now - self._avoid_phase_start_ts
            if elapsed < self._avoid_forward_seconds():
                self.set_cmd_vel(self._avoid_forward_speed(), 0.0, 0.0)
                return True
            self._avoid_phase = 3
            self._avoid_phase_start_ts = now
            elapsed = 0.0
            print("[避障] 阶段3：反向横移回赛道")

        if self._avoid_phase == 3:
            if elapsed < self._avoid_return_shift_seconds():
                self.set_cmd_vel(
                    0.0,
                    -self._avoid_shift_y_sign * self._avoid_side_speed(),
                    0.0)
                return True

        avoid_duration = 0.0
        if self._avoid_start_ts > 0.0:
            avoid_duration = time.time() - self._avoid_start_ts
        if (avoid_duration > 0.0 and
                self.mode in (self.MODE_LEFT_LOOP, self.MODE_RIGHT_LOOP)):
            timer_pause = max(
                0.0,
                avoid_duration - self.LOOP_OBSTACLE_TIMER_DISCOUNT_SECONDS)
            self._loop_ring_start_ts += timer_pause
            print("[避障] 环岛出环计时暂停 %.1fs，继续环中巡线" %
                  timer_pause)

        self._avoid_active = False
        self._avoid_phase = 0
        self._avoid_start_ts = 0.0
        self._avoid_done_count += 1
        self._avoid_confirm_cnt = 0
        self._err_filtered = 0.0
        self.last_ERR = 0.0
        self._last_distance_ts = time.time()
        if self.front_range_state is not None:
            self.front_range_state.clear()
        self.set_cmd_vel(0.0, 0.0, 0.0)
        print("[避障] 完成，恢复原巡线逻辑")
        return True

    # ================================================================
    #  主循环 (每控制周期调用)
    # ================================================================
    def update(self):
        if not self.running:
            return

        if self.check_front_force_stop():
            return

        self._integrate_stage_distance()

        if self._avoid_active:
            self._run_obstacle_avoidance()
            return

        if self._check_obstacle_avoid_trigger():
            self._run_obstacle_avoidance()
            return

        ret, img = self.cap.read()
        if not ret:
            if self.verbose:
                print("[警告] 摄像头读取失败")
            return

        # ---- 读图取误差 ----
        self.img_err.shared_data["lukou_flag"] = self._route_flag

        if self.verbose:
            # 调试模式: 正常输出
            (img, ERR,
             _,                  # zhangai_flag
             self._vision_total,
             self.huan_start_flag_now,
             self._right_start_x,
             self._left_start_x,
             _, _,              # jinru_flag / jinru_flag_R (不再使用)
             _,
             _,
            ) = self.img_err.get_err(cv2.flip(img, 1))
        else:
            # 静默模式: 抑制 img_err 模块内部的 print 输出
            with suppress_stdout():
                (img, ERR,
                 _,
                 self._vision_total,
                 self.huan_start_flag_now,
                 self._right_start_x,
                 self._left_start_x,
                 _, _,
                 _,
                 _,
                ) = self.img_err.get_err(cv2.flip(img, 1))

        # 调试窗口 (仅在 --debug 模式下显示)
        if self.verbose:
            cv2.imshow("Get_ERR (调试)", img)
            cv2.waitKey(1)

        ERR = -ERR
        self.ERR = ERR
        self._integrate_stage_distance()

        # ---- 根据模式分发 ----
        if self.mode == self.MODE_STRAIGHT:
            self._follow_straight(ERR)
        elif self.mode == self.MODE_LEFT_LOOP:
            self._follow_left_loop()
        elif self.mode == self.MODE_RIGHT_LOOP:
            self._follow_right_loop()


    # ================================================================
    #  直行巡线 (mode=1)
    #  阶段: 0=起步稳定 → 1=弱巡线 → 2=左转45° → 3=弱巡线
    #        → 4=左转35° → 5=低速直行停车
    # ================================================================
    STRAIGHT_START_CYCLES = 6       # 约0.4s，禁用PID防止入口抽搐
    STRAIGHT_APPROACH_CYCLES_1 = 100
    STRAIGHT_APPROACH_CYCLES_2 = 92
    STRAIGHT_START_DISTANCE = 0.0
    STRAIGHT_APPROACH_DISTANCE_1 = 1.65
    STRAIGHT_APPROACH_DISTANCE_2 = 1.35
    # 第一段弱巡线分两段：
    # 前半段先把车头轻微扶正，后半段只保留很轻的纠偏，避免被持续带偏转向。
    # =====================================================================
    # 【比赛前停车现场调参区 - 直行终点】
    # 进入最后直行停车段后生效。视觉停车优先，距离/时间只做兜底。
    # MIN_DISTANCE 调大 = 更晚开始允许视觉停车，避免过早停。
    # MAX_DISTANCE/MAX_SECONDS 调小 = 视觉失效时更早强制停车。
    # =====================================================================
    STRAIGHT_FINAL_MIN_DISTANCE = 1.50   # 最后段至少走到该距离后，才允许视觉停车
    STRAIGHT_FINAL_MAX_DISTANCE = 2.50   # 视觉未触发时，达到该距离强制停车
    STRAIGHT_FINAL_MAX_SECONDS = 30.0    # 视觉/距离异常时，达到该时间强制停车
    STRAIGHT_LIDAR_ARM_RATIO = 0.50      # 最后直行段走到该比例后，才允许雷达停车，避免提前误触发
    PARK_CONFIRM_FRAMES = 3              # 视觉连续确认帧数；越大越稳但停车更晚
    # =====================================================================
    # 【比赛前停车现场调参区结束 - 直行终点】
    # =====================================================================

    STRAIGHT_START_SPEED = 0.05
    STRAIGHT_TRACK_SPEED = 0.105
    STRAIGHT_FINAL_SPEED = 0.095
    STRAIGHT_TURN_SPEED = 0.42
    STRAIGHT_FINAL_TURN_ANGLE = math.radians(35)  # 入最后直行段前的第二次左转，独立于环岛参数
    STRAIGHT_LEFT_OFFSET_RATIO = 15.0 / 42.0      # 保留给调试用
    STRAIGHT_LEFT_NOMINAL_WIDTH = 294.0           # 保留给调试用
    STRAIGHT_FINAL_LEFT_OFFSET_PX = 140.0         # 最后直行段只看左线时的固定偏移，约20cm
    STRAIGHT_FINAL_ERR_BIAS = 22.0                # 正值让车更靠左线
    STRAIGHT_FINAL_LINE_KP = 0.0042
    STRAIGHT_FINAL_LINE_KD = 0.0080
    STRAIGHT_FINAL_YAW_KP = 0.16
    STRAIGHT_FINAL_YAW_LIMIT = 0.09
    STRAIGHT_FINAL_YAW_LOCK_DISTANCE = 0.35
    STRAIGHT_FINAL_STEERING_LOCK_RATIO = 0.40  # 最后直行段走到40%后锁死方向，不再巡线转车头
    STRAIGHT_FINAL_YAW_SIGN = -1.0       # 最后直行段实测：原 yaw 修正会持续右打，故单独反向

    def _follow_straight(self, ERR):
        """直行路线: 起步先稳住，再用弱PID巡线，转向只看IMU。"""
        if self._loop_stage == 0:
            self._loop_entry_cnt += 1
            self.pid_linear_x = self.STRAIGHT_START_SPEED
            self.pid_linear_y = 0.0
            self.pid_angular_z = 0.0
            self.last_ERR = 0.0
            self._err_filtered = 0.0
            if self._stage_distance_m >= self.STRAIGHT_START_DISTANCE:
                self._loop_stage = 1
                self._loop_entry_cnt = 0
                self._reset_stage_distance()
                self._turn_start_yaw = self.car_yaw_r
                print("\n[直行-起步] 稳定完成，进入第一段弱巡线")
        elif self._loop_stage == 1:
            self._loop_entry_cnt += 1
            self._run_pid_steering(ERR, speed=self.STRAIGHT_TRACK_SPEED,
                                   angular_limit=0.08, kp=0.0008, kd=0.0025)
            if self._stage_distance_m >= self.STRAIGHT_APPROACH_DISTANCE_1:
                self._loop_stage = 2
                self._loop_entry_cnt = 0
                self._reset_stage_distance()
                self._turn_start_yaw = self.car_yaw_r
                self._err_filtered = 0.0
                self.last_ERR = 0.0
                print("\n[直行-段1] 完成，开始第一次左转45°")

        elif self._loop_stage == 2:
            if self._turn_relative(self.LOOP_TURN_45, "第一次左转45°"):
                self._loop_stage = 3
                self._loop_entry_cnt = 0
                self._reset_stage_distance()

        elif self._loop_stage == 3:
            self._loop_entry_cnt += 1
            self._run_pid_steering(ERR, speed=0.095,
                                   angular_limit=0.08, kp=0.0008, kd=0.0025)
            if self._stage_distance_m >= self.STRAIGHT_APPROACH_DISTANCE_2:
                self._loop_stage = 4
                self._loop_entry_cnt = 0
                self._reset_stage_distance()
                self._turn_start_yaw = self.car_yaw_r
                self._err_filtered = 0.0
                self.last_ERR = 0.0
                print("\n[直行-段2] 完成，开始第二次左转35°")

        elif self._loop_stage == 4:
            if self._turn_relative(self.STRAIGHT_FINAL_TURN_ANGLE, "第二次左转35°"):
                self._loop_stage = 5
                self._loop_entry_cnt = 0
                self._reset_stage_distance()
                self._turn_start_yaw = self.car_yaw_r
                self._park_confirm_cnt = 0
                self._parking_deadline_ts = 0.0
                self._final_left_err_filtered = 0.0
                self._final_left_last_err = 0.0
                self._final_yaw_locked = False

        elif self._loop_stage == 5:
            self._loop_entry_cnt += 1
            # 直行最后停车改为纯雷达逻辑：这里只负责继续沿左侧直线前进。
            # 真正停车只由 check_front_force_stop() 在 update()/速度发布线程中触发。
            self._run_final_left_line_steering()

    def _turn_relative(self, angle, label):
        target = self._turn_start_yaw + angle
        if target > math.pi:
            target -= 2.0 * math.pi
        diff = self._shortest_angle_diff(target, self.car_yaw_r)
        if abs(diff) < self.LOOP_TURN_TOLERANCE:
            self.pid_linear_x = 0.0
            self.pid_angular_z = 0.0
            self._turn_start_yaw = self.car_yaw_r
            print("\n[直行] %s完成 (yaw=%.2f°)" %
                  (label, math.degrees(self.car_yaw_r)))
            return True
        self.pid_linear_x = 0.0
        self.pid_linear_y = 0.0
        self.pid_angular_z = self.STRAIGHT_TURN_SPEED if diff > 0 else -self.STRAIGHT_TURN_SPEED
        return False

    def _straight_parking_candidate(self, ERR):
        width = self._right_start_x - self._left_start_x
        return (abs(ERR) < 35 and self._vision_total > 120 and width > 260)

    def _run_final_left_line_steering(self):
        """最后直行段: 只看左线做固定偏移巡线，避免右线遮挡影响。"""
        self.pid_linear_x = self.STRAIGHT_FINAL_SPEED
        self.pid_linear_y = 0.0
        lock_distance = self.STRAIGHT_FINAL_MAX_DISTANCE * self.STRAIGHT_FINAL_STEERING_LOCK_RATIO
        if self._stage_distance_m >= lock_distance:
            self.pid_angular_z = 0.0
            if not self._final_yaw_locked:
                self._final_yaw_locked = True
                print("\n[直行-最后段] 已走到40%，锁死方向直行")
            return

        left_x = float(self._left_start_x)
        line_valid = 8.0 < left_x < 170.0
        if line_valid:
            target_x = left_x + self.STRAIGHT_FINAL_LEFT_OFFSET_PX
            line_err = 160.0 - target_x + self.STRAIGHT_FINAL_ERR_BIAS
            self._final_left_err_filtered = (
                0.38 * line_err + 0.62 * self._final_left_err_filtered)
            f_err = self._final_left_err_filtered
            d_err = f_err - self._final_left_last_err
            self._final_left_last_err = f_err

            line_z = self.STRAIGHT_FINAL_LINE_KP * f_err + self.STRAIGHT_FINAL_LINE_KD * d_err
            self.pid_angular_z = self._clamp(line_z, -0.12, 0.12)
        else:
            self.pid_angular_z = 0.0

    @staticmethod
    def _clamp(value, low, high):
        if value < low:
            return low
        if value > high:
            return high
        return value

    def _run_pid_steering(self, ERR, speed=None, angular_limit=None, kp=None, kd=None,
                          filter_err=True, deadband=True, deadband_value=0.5):
        """PID 巡线纠偏 (共用，含低通滤波抗抽搐)"""
        # ---- 低通滤波: 抑制高频噪声 ----
        if filter_err:
            self._err_filtered = (self._err_alpha * ERR +
                                  (1.0 - self._err_alpha) * self._err_filtered)
            fERR = self._err_filtered
        else:
            fERR = ERR

        # ---- 死区: 微小误差不响应 ----
        if deadband and abs(fERR) < deadband_value:
            fERR = 0.0

        self.pid_linear_x = self._stage_speed() if speed is None else speed
        self.pid_linear_y = 0.0
        use_kp = self.kp if kp is None else kp
        use_kd = self.kd if kd is None else kd
        self.pid_angular_z = use_kp * fERR + use_kd * (fERR - self.last_ERR)
        self.last_ERR = fERR
        limit = angular_limit
        if limit is None:
            limit = 0.087 if self.huan_start_flag_now == 0 else 0.698
        self.pid_angular_z = self._clamp(self.pid_angular_z, -limit, limit)

    # ================================================================
    #  左环岛 (mode=0) — 环中巡线 → 出环停车 (入环直行+转弯已删除)
    # ================================================================
    def _follow_left_loop(self):
        """左环岛: 环中沿弧巡线 → 出环回正停车"""
        if self._loop_stage == 0:
            # 阶段0: 沿环巡线 (大转角限幅)
            self._loop_entry_cnt += 1
            loop_elapsed = time.time() - self._loop_ring_start_ts
            if (loop_elapsed >= self.LOOP_RING_TIMEOUT_SECONDS and
                    self._loop_entry_cnt >= self.LOOP_EXIT_FLAG_MIN_CYCLES and
                    (self.huan_start_flag_now == 777 or
                     self._park_confirm_cnt > 0)):
                if self._park_confirm_cnt == 0:
                    self._reset_stage_distance()
                self._park_confirm_cnt += 1
            else:
                self._park_confirm_cnt = 0

            if self._park_confirm_cnt >= self.LOOP_EXIT_FLAG_CONFIRM_FRAMES:
                self._loop_stage = 1
                self._loop_entry_cnt = 0
                self._park_confirm_cnt = 0
                self._left_exit_deadline_ts = time.time() + self.LEFT_LOOP_EXIT_SECONDS
                self.last_ERR = 0.0
                self._err_filtered = 0.0
                self.set_cmd_vel(0.12, 0.0, 0.0)
                self._turn_start_yaw = self.car_yaw_r
                print("\n[左环] 检测到777，进入出环阶段")
            elif loop_elapsed >= self.LOOP_RING_TIMEOUT_SECONDS:
                self._loop_stage = 1
                self._loop_entry_cnt = 0
                self._park_confirm_cnt = 0
                self._left_exit_deadline_ts = time.time() + self.LEFT_LOOP_EXIT_SECONDS
                self.last_ERR = 0.0
                self._err_filtered = 0.0
                self.set_cmd_vel(0.12, 0.0, 0.0)
                self._turn_start_yaw = self.car_yaw_r
                self._reset_stage_distance()
                print("\n[左环] 进入出环阶段")
            elif self._park_confirm_cnt > 0:
                self.set_cmd_vel(0.12, 0.0, 0.0)
            else:
                self._run_pid_steering(
                    self.ERR + self.LEFT_LOOP_ERR_BIAS,
                    speed=self.pid_goal_vel,
                    angular_limit=self.LEFT_LOOP_PID_ANGULAR_LIMIT,
                    kd=0.0, filter_err=False, deadband=False)

        elif self._loop_stage == 1:
            # 阶段1: 左环出环直行，按真实时间停车，避免视觉帧率导致位置漂移。
            self._loop_entry_cnt += 1
            if time.time() < self._left_exit_deadline_ts:
                self.set_cmd_vel(0.12, 0.0, 0.0)
                if self._loop_entry_cnt % 10 == 0 or self._loop_entry_cnt == 1:
                    pct = int(self._loop_entry_cnt * 100.0 /
                              self.LEFT_LOOP_EXIT_CYCLES)
                    print("\r[左环] 出环直行... %d%% (%d/%d)" %
                          (min(pct, 100), self._loop_entry_cnt,
                           self.LEFT_LOOP_EXIT_CYCLES), end='')
                    sys.stdout.flush()
            else:
                self.notify_task5_done("left_loop_exit")
                self.stop()
                print("\n>>> [LineFollower] 左环完成，固定出环距离停车 <<<")

    # ================================================================
    #  右环岛 (mode=2) — 环中巡线 → 出环停车 (入环直行+转弯已删除)
    # ================================================================
    def _follow_right_loop(self):
        """右环岛: 环中沿弧巡线 → 出环回正停车"""
        if self._loop_stage == 0:
            # 阶段0: 沿环巡线
            self._loop_entry_cnt += 1
            loop_elapsed = time.time() - self._loop_ring_start_ts
            if (loop_elapsed >= self.LOOP_RING_TIMEOUT_SECONDS and
                    self._loop_entry_cnt >= self.RIGHT_LOOP_EXIT_FLAG_MIN_CYCLES and
                    self.huan_start_flag_now == 666):
                if self._park_confirm_cnt == 0:
                    self._reset_stage_distance()
                self._park_confirm_cnt += 1
            else:
                self._park_confirm_cnt = 0

            if self._park_confirm_cnt >= self.LOOP_EXIT_FLAG_CONFIRM_FRAMES:
                self._loop_stage = 1
                self._loop_entry_cnt = 0
                self._park_confirm_cnt = 0
                self._right_exit_deadline_ts = time.time() + self.RIGHT_LOOP_EXIT_SECONDS
                self.last_ERR = 0.0
                self._err_filtered = 0.0
                self.set_cmd_vel(0.12, 0.0, 0.0)
                self._turn_start_yaw = self.car_yaw_r
                print("\n[右环] 检测到666，进入出环阶段")
            elif loop_elapsed >= self.LOOP_RING_TIMEOUT_SECONDS:
                self._loop_stage = 1
                self._loop_entry_cnt = 0
                self._park_confirm_cnt = 0
                self._right_exit_deadline_ts = time.time() + self.RIGHT_LOOP_EXIT_SECONDS
                self.last_ERR = 0.0
                self._err_filtered = 0.0
                self.set_cmd_vel(0.12, 0.0, 0.0)
                self._turn_start_yaw = self.car_yaw_r
                self._reset_stage_distance()
                print("\n[右环] 进入出环阶段")
            else:
                self._run_pid_steering(
                    self.ERR + self.RIGHT_LOOP_ERR_BIAS,
                    speed=self.pid_goal_vel,
                    angular_limit=self.RIGHT_LOOP_PID_ANGULAR_LIMIT,
                    kd=0.0, filter_err=False, deadband=False)

        elif self._loop_stage == 1:
            # 阶段1: 右环出环直行，按真实时间停车，避免 debug/视觉帧率导致位置漂移。
            self._loop_entry_cnt += 1
            if time.time() < self._right_exit_deadline_ts:
                self.set_cmd_vel(0.12, 0.0, 0.0)
            else:
                self.notify_task5_done("right_loop_exit")
                self.stop()
                print("\n>>> [LineFollower] 右环完成，定时出环停车 <<<")

    # ================================================================
    #  车体朝向接口
    # ================================================================
    @property
    def car_yaw_r(self):
        return self._car_yaw_r

    @car_yaw_r.setter
    def car_yaw_r(self, value):
        self._car_yaw_r = value

    def get_cmd_vel(self):
        with self._cmd_lock:
            if self._stop_requested or not self.running:
                return 0.0, 0.0, 0.0
            return self.pid_linear_x, self.pid_linear_y, self.pid_angular_z

    def set_cmd_vel(self, linear_x, linear_y, angular_z):
        with self._cmd_lock:
            self.pid_linear_x = linear_x
            self.pid_linear_y = linear_y
            self.pid_angular_z = angular_z

    def notify_task5_done(self, reason):
        """子任务5语音占位：终点停稳后播报“任务完成”。"""
        if self._task5_done_reported:
            return
        self._task5_done_reported = True
        # 赛题要求：停稳后10秒内开始播报，30秒内完成。
        voice_broadcast(
            'SUBTASK5_DONE',
            TASK5_DONE_SPEECH,
            route_mode=self.mode,
            route_name=self.MODE_NAMES.get(self.mode, '未知路线'),
            reason=reason,
        )

    def check_front_force_stop(self):
        if self.front_range_state is None:
            return False
        if not self.running:
            return False

        if self.mode == self.MODE_STRAIGHT and self._loop_stage == 5:
            lidar_arm_distance = (
                self.STRAIGHT_FINAL_MAX_DISTANCE *
                self.STRAIGHT_LIDAR_ARM_RATIO)
        elif (self.mode in (self.MODE_LEFT_LOOP, self.MODE_RIGHT_LOOP) and
              self._loop_stage == 1):
            lidar_arm_distance = self.LOOP_LIDAR_ARM_DISTANCE
        else:
            return False

        if self._stage_distance_m < lidar_arm_distance:
            return False

        distance_m, stamp = self.front_range_state.get()
        if distance_m is None:
            return False

        age = time.time() - stamp
        if (age <= self.FRONT_FORCE_STOP_MAX_AGE and
                distance_m <= self.FRONT_FORCE_STOP_DISTANCE):
            self.notify_task5_done("front_lidar_45cm")
            self.stop()
            print("\n>>> [LineFollower] 雷达前方 %.2fm <= %.2fm，强制停车 <<<" %
                  (distance_m, self.FRONT_FORCE_STOP_DISTANCE))
            return True
        return False

    def stop(self):
        self._stop_requested = True
        self.running = False
        self.set_cmd_vel(0.0, 0.0, 0.0)


def publish_velocity_loop(follower, pub_vel, stop_event, hz=30):
    """独立发布速度，避免视觉处理阻塞导致底盘超时走停。"""
    rate = rospy.Rate(hz)
    while not rospy.is_shutdown() and not stop_event.is_set():
        linear_x, linear_y, angular_z = follower.get_cmd_vel()
        if follower.running and follower.check_front_force_stop():
            linear_x = 0.0
            linear_y = 0.0
            angular_z = 0.0
        if follower.running and follower._loop_stage == 1:
            now = time.time()
            deadline_ts = 0.0
            if follower.mode == follower.MODE_LEFT_LOOP:
                deadline_ts = follower._left_exit_deadline_ts
                if deadline_ts <= 0.0:
                    deadline_ts = now + follower.LEFT_LOOP_EXIT_SECONDS
                    follower._left_exit_deadline_ts = deadline_ts
            elif follower.mode == follower.MODE_RIGHT_LOOP:
                deadline_ts = follower._right_exit_deadline_ts
                if deadline_ts <= 0.0:
                    deadline_ts = now + follower.RIGHT_LOOP_EXIT_SECONDS
                    follower._right_exit_deadline_ts = deadline_ts
            if deadline_ts > 0.0 and now >= deadline_ts:
                follower.stop()
                linear_x = 0.0
                linear_y = 0.0
                angular_z = 0.0
            elif follower.mode in (follower.MODE_LEFT_LOOP, follower.MODE_RIGHT_LOOP):
                linear_x = 0.12
                linear_y = 0.0
                angular_z = 0.0
        twist = Twist()
        twist.linear.x = linear_x
        twist.linear.y = linear_y
        twist.angular.z = angular_z
        try:
            pub_vel.publish(twist)
        except Exception as e:
            if follower.verbose:
                print("[LineFollower] 速度发布线程退出: %s" % e)
            break
        rate.sleep()


def publish_stop(pub_vel, count=8, hz=30):
    rate = rospy.Rate(hz)
    twist = Twist()
    for _ in range(count):
        if rospy.is_shutdown():
            break
        pub_vel.publish(twist)
        rate.sleep()


# ================================================================
#  键盘输入线程
# ================================================================
def key_input_thread(follower, control_state):
    """Manual override thread; automatic traffic selection remains the default."""
    print("")
    print("  ╔══════════════════════════════════════╗")
    print("  ║   红绿灯自动选路，键盘可手动覆盖       ║")
    print("  ║                                      ║")
    print("  ║   0 = 左环岛    1 = 直行巡线         ║")
    print("  ║   2 = 右环岛    q = 退出             ║")
    print("  ╚══════════════════════════════════════╝")
    print("  导航和识别期间输入 0/1/2 可覆盖路线")
    print("")

    while follower.running:
        try:
            key = input_func("  请输入指令 >> ").strip()
            if key == '0':
                control_state["manual_mode"] = 0
                if control_state.get("line_started"):
                    follower.set_mode(0)
                print("  手动路线: 左环岛(0)")
            elif key == '1':
                control_state["manual_mode"] = 1
                if control_state.get("line_started"):
                    follower.set_mode(1)
                print("  手动路线: 直行巡线(1)")
            elif key == '2':
                control_state["manual_mode"] = 2
                if control_state.get("line_started"):
                    follower.set_mode(2)
                print("  手动路线: 右环岛(2)")
            elif key.lower() == 'q':
                control_state["quit"] = True
                follower.stop()
                print("\n  退出控制")
                break
            elif key == '':
                pass  # 忽略空输入
            else:
                print("  [提示] 请输入 0/1/2/q 后按回车")
        except (EOFError, KeyboardInterrupt):
            break
        except Exception as e:
            if follower.verbose:
                print("  [键盘输入异常] %s" % e)
            break


# ================================================================
#  独立运行
# ================================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="导航到红绿灯后自动选路并进入巡线")
    parser.add_argument('--debug', action='store_true',
                        help='调试模式: 显示摄像头窗口和详细日志')
    parser.add_argument('--camera', type=int, default=0,
                        help='摄像头 ID (默认 0)')
    parser.add_argument('--no-camera-profile', action='store_true',
                        help='不写入红绿灯/巡线摄像头参数')
    parser.add_argument('--no-camera-restore', action='store_true',
                        help='退出时不恢复启动前摄像头参数')
    parser.add_argument('--goal-x', type=float, default=0.25,
                        help='红绿灯前导航点 x (默认 0.25)')
    parser.add_argument('--goal-y', type=float, default=-3.20,
                        help='红绿灯前导航点 y (默认 -3.20)')
    parser.add_argument('--goal-yaw-deg', type=float, default=-90.0,
                        help='导航点目标朝向，单位度 (默认 -90)')
    parser.add_argument('--nav-timeout', type=float, default=120.0,
                        help='导航超时时间，单位秒')
    parser.add_argument('--initialpose-x', type=float, default=None,
                        help='启动红绿灯导航前重置AMCL的x坐标')
    parser.add_argument('--initialpose-y', type=float, default=None,
                        help='启动红绿灯导航前重置AMCL的y坐标')
    parser.add_argument('--initialpose-yaw-deg', type=float, default=None,
                        help='启动红绿灯导航前重置AMCL的yaw角，单位度')
    parser.add_argument('--initialpose-label', default='boot-handoff',
                        help='启动initialpose日志标签')
    parser.add_argument('--initialpose-settle-s', type=float, default=1.0,
                        help='发布initialpose后的AMCL稳定等待时间')
    parser.add_argument('--traffic-timeout', type=float, default=120.0,
                        help='红绿灯识别超时时间，单位秒')
    parser.add_argument('--traffic-confirm', type=int, default=2,
                        help='方向连续确认帧数 (默认 2)')
    parser.add_argument('--traffic-rounds', type=int, default=2,
                        help='需要跨灯态确认的识别轮数 (默认 2，第一轮不前进)')
    parser.add_argument('--traffic-conf', type=float, default=0.50,
                        help='红绿灯 YOLO 置信度阈值 (默认 0.50)')
    parser.add_argument('--traffic-model', default=TRAFFIC_WEIGHTS_DEFAULT,
                        help='红绿灯 YOLO 权重路径')
    parser.add_argument('--traffic-advance-m', type=float, default=0.15,
                        help='识别方向后进入巡线前先前进的距离(m)')
    parser.add_argument('--traffic-turn-deg', type=float, default=60.0,
                        help='左/右路线进入巡线前的预转角度(deg)')
    parser.add_argument('--traffic-flip', dest='traffic_flip',
                        action='store_true', default=True,
                        help='红绿灯识别前水平翻转画面，默认开启')
    parser.add_argument('--no-traffic-flip', dest='traffic_flip',
                        action='store_false',
                        help='关闭红绿灯识别前水平翻转')
    parser.add_argument('--no-traffic-window', action='store_true',
                        help='不显示红绿灯识别窗口')
    parser.add_argument('--scan-topic', default='/scan',
                        help='雷达 LaserScan 话题，默认 /scan')
    args = parser.parse_args()

    # img_err_new9 属于讯飞 ucar 教学套件 (meq 包)，不在本仓库内，
    # 从工作空间路径加载；也可把 meq 目录加入 PYTHONPATH。
    for _p in (TRAFFIC_MEQ_ROOT, TRAFFIC_YOLO_ROOT):
        if _p and _p not in sys.path:
            sys.path.insert(0, _p)
    import img_err_new9

    rospy.init_node('line_follower_nav', anonymous=True)
    pub_vel = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped,
                                queue_size=1, latch=True)
    cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
    initialpose_pub = rospy.Publisher(
        '/initialpose', PoseWithCovarianceStamped, queue_size=1)

    camera_device = _camera_device_path(args.camera)
    camera_restore_controls = []
    camera_control_names = merged_camera_control_names(
        TRAFFIC_CAMERA_CONTROLS, LINE_FOLLOW_CAMERA_CONTROLS)
    if not args.no_camera_profile:
        camera_restore_controls = snapshot_camera_controls(
            camera_device, camera_control_names, args.debug)
        apply_camera_controls(
            camera_device, TRAFFIC_CAMERA_CONTROLS, args.debug,
            "红绿灯摄像头参数")

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print("[错误] 无法打开摄像头 (ID=%d)" % args.camera)
        if camera_restore_controls and not args.no_camera_restore:
            apply_camera_controls(
                camera_device, camera_restore_controls, args.debug,
                "启动前摄像头参数")
        sys.exit(1)
    # 减小摄像头缓冲区，确保 cap.read() 拿到的总是最新帧，避免延迟累积
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 20)
    if not args.no_camera_profile:
        apply_opencv_camera_controls(
            cap, TRAFFIC_CAMERA_CONTROLS, args.debug, "红绿灯摄像头参数")

    front_range_state = _FrontRangeState()
    follower = LineFollower(
        cap, img_err_new9, verbose=args.debug,
        front_range_state=front_range_state)

    # ---- IMU 订阅: 更新车体朝向 ----
    def imu_callback(msg):
        """从 IMU 四元数提取 yaw"""
        q = msg.orientation
        follower.car_yaw_r = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
    sub_imu = rospy.Subscriber('/imu', Imu, imu_callback, queue_size=1)

    amcl_state = _PoseState()
    odom_state = _PoseState()
    sub_amcl = rospy.Subscriber(
        '/amcl_pose', PoseWithCovarianceStamped, _amcl_callback,
        callback_args=amcl_state, queue_size=1)
    sub_odom = rospy.Subscriber(
        '/odom', Odometry, _odom_callback,
        callback_args=odom_state, queue_size=1)
    sub_scan = rospy.Subscriber(
        args.scan_topic, LaserScan, _scan_callback,
        callback_args=front_range_state, queue_size=1)

    initialpose_values = (
        args.initialpose_x, args.initialpose_y, args.initialpose_yaw_deg)
    if all(v is not None for v in initialpose_values):
        publish_boot_initialpose(
            initialpose_pub,
            args.initialpose_x,
            args.initialpose_y,
            math.radians(args.initialpose_yaw_deg),
            args.initialpose_label,
            args.initialpose_settle_s)
        clear_move_base_costmaps("BOOT_INIT")
    elif any(v is not None for v in initialpose_values):
        print("[BOOT_INIT][SKIP] incomplete initialpose args: x=%s y=%s yaw=%s" %
              (args.initialpose_x, args.initialpose_y,
               args.initialpose_yaw_deg))
    else:
        print("[BOOT_INIT][SKIP] no handoff initialpose args")

    control_state = {
        "manual_mode": None,
        "line_started": False,
        "quit": False,
    }

    # Keyboard remains available as a manual override, but never blocks the
    # automatic navigation/traffic-light startup path.
    t = threading.Thread(
        target=key_input_thread, args=(follower, control_state))
    t.daemon = True
    t.start()

    pub_thread = None
    stop_publish_event = None
    rate = rospy.Rate(15)

    try:
        print("\n[BOOT] 1/4 控制与相机已就绪，红绿灯模型将在导航点加载")
        print("[BOOT] 2/4 前往红绿灯导航点 (%.2f, %.2f, %.0fdeg)" %
              (args.goal_x, args.goal_y, args.goal_yaw_deg))

        navigation_ok = navigate_to_point_named(
            goal_pub, cancel_pub, amcl_state, pub_vel,
            args.goal_x, args.goal_y,
            math.radians(args.goal_yaw_deg),
            "BOOT_NAV",
            timeout_s=args.nav_timeout,
            position_tolerance=BOOT_NAV_POSITION_TOLERANCE,
            yaw_tolerance=math.pi,
            control_state=control_state)
        if not navigation_ok or control_state.get("quit"):
            print("[LineFollower] 导航阶段结束，未启动巡线")
        else:
            correct_yaw_to(
                pub_vel, amcl_state, math.radians(args.goal_yaw_deg),
                label="BOOT_YAW", tolerance_deg=5.0, timeout_s=6.0,
                control_state=control_state)
            print("[BOOT] 3/4 导航与朝向完成，准备红绿灯识别")
            manual_mode = control_state.get("manual_mode")
            if manual_mode is not None:
                mode = manual_mode
                traffic_label = {
                    0: "left", 1: "straight", 2: "right"
                }[mode]
                print("[TRAFFIC] 使用已有键盘路线: %s" % traffic_label)
            else:
                if not args.no_camera_profile:
                    apply_camera_profile(
                        camera_device, cap, TRAFFIC_CAMERA_CONTROLS,
                        args.debug, "红绿灯摄像头参数")
                detector = TrafficDetector(
                    args.traffic_model,
                    imgsz=320,
                    conf=args.traffic_conf,
                    debug=args.debug,
                    flip=args.traffic_flip,
                    show_window=not args.no_traffic_window)
                mode, traffic_label = detect_traffic_route(
                    detector, cap, control_state,
                    confirm_frames=max(1, args.traffic_confirm),
                    timeout_s=args.traffic_timeout,
                    debug=args.debug,
                    detect_rounds=max(1, args.traffic_rounds))

            if mode is None or control_state.get("quit"):
                print("[LineFollower] 未得到有效路线，保持停车")
            else:
                # The latest keyboard value wins if it was entered while the
                # detector was running.
                if control_state.get("manual_mode") is not None:
                    mode = control_state["manual_mode"]
                    traffic_label = {
                        0: "left", 1: "straight", 2: "right"
                    }[mode]
                print("[TRAFFIC] 最终采用方向=%s mode=%d" %
                      (TRAFFIC_VOICE_TEXT.get(traffic_label, traffic_label),
                       mode))
                advance_m = max(0.0, args.traffic_advance_m)
                turn_deg = max(0.0, args.traffic_turn_deg)
                print("[TRAFFIC] 路线=%s mode=%d，先前进 %.0fcm" %
                      (traffic_label, mode, advance_m * 100.0))
                if advance_forward(
                        pub_vel, odom_state,
                        distance_m=advance_m,
                        speed=0.10,
                        timeout_s=5.0,
                        control_state=control_state):
                    turn_ok = True
                    if mode == follower.MODE_LEFT_LOOP:
                        turn_ok = turn_relative(
                            pub_vel, odom_state, math.radians(turn_deg),
                            speed=0.35, tolerance=0.05, timeout_s=6.0,
                            control_state=control_state)
                    elif mode == follower.MODE_RIGHT_LOOP:
                        turn_ok = turn_relative(
                            pub_vel, odom_state, -math.radians(turn_deg),
                            speed=0.35, tolerance=0.05, timeout_s=6.0,
                            control_state=control_state)
                    else:
                        turn_ok = turn_relative(
                            pub_vel, odom_state, 0.0,
                            control_state=control_state)

                    if turn_ok:
                        if not args.no_camera_profile:
                            apply_camera_profile(
                                camera_device, cap, LINE_FOLLOW_CAMERA_CONTROLS,
                                args.debug, "巡线摄像头参数")
                        follower.set_mode(mode)
                        control_state["line_started"] = True
                        print("[BOOT] 4/4 自动进入巡线: %s\n" %
                              follower.MODE_NAMES[mode])

                        stop_publish_event = threading.Event()
                        pub_thread = threading.Thread(
                            target=publish_velocity_loop,
                            args=(follower, pub_vel, stop_publish_event, 30))
                        pub_thread.daemon = True
                        pub_thread.start()

                        while (not rospy.is_shutdown() and follower.running and
                               not control_state.get("quit")):
                            follower.update()
                            rate.sleep()
                        if (not rospy.is_shutdown() and
                                not control_state.get("quit")):
                            if stop_publish_event is not None:
                                stop_publish_event.set()
                            if pub_thread is not None:
                                pub_thread.join(0.5)
                                pub_thread = None
                            publish_stop(pub_vel, count=12)
                            if POST_PARK_NAV_ENABLED:
                                post_park_navigation_fallback(
                                    mode, goal_pub, cancel_pub, amcl_state,
                                    pub_vel, control_state=control_state)
    except KeyboardInterrupt:
        print("\n[LineFollower] 用户中断")
    finally:
        follower.stop()
        if stop_publish_event is not None:
            stop_publish_event.set()
        if pub_thread is not None:
            pub_thread.join(0.5)
        cancel_move_base(cancel_pub)
        publish_stop(pub_vel, count=20)
        cap.release()
        if camera_restore_controls and not args.no_camera_restore:
            apply_camera_controls(
                camera_device, camera_restore_controls, args.debug,
                "启动前摄像头参数")
        cv2.destroyAllWindows()
        print("[LineFollower] 节点已退出")
