#!/usr/bin/env python3
"""生产区厂牌停车 + 仿真协同 + 红绿灯巡线整合入口"""

import cv2, torch, numpy as np, math, rospy, sys, time, threading, os, subprocess, gc, json
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped, PolygonStamped
from std_srvs.srv import Empty
from actionlib_msgs.msg import GoalID

SCRIPT_DIR=os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0,SCRIPT_DIR)
# 第三方依赖根目录：默认按车载环境，可用环境变量覆盖
UCAR_HOME = os.environ.get('UCAR_HOME', '/home/ucar')
YOLO_ROOT = os.environ.get('TRAFFIC_YOLO_ROOT', os.path.join(UCAR_HOME, 'yolov5-v1.0'))
MEQ_ROOT = os.environ.get('TRAFFIC_MEQ_ROOT', os.path.join(UCAR_HOME, 'ucar4_ws/src/meq'))
sys.path.insert(0, YOLO_ROOT)
sys.path.insert(0, MEQ_ROOT)
from utils import torch_utils
from utils.utils import non_max_suppression, scale_coords

try:
    from car_test_client import (
        DEFAULT_SIM_PC_IP as GAZEBO_DEFAULT_SIM_PC_IP,
        DEFAULT_SIM_PC_PORT as GAZEBO_DEFAULT_SIM_PC_PORT,
        DEFAULT_RESULT_TIMEOUT as GAZEBO_DEFAULT_RESULT_TIMEOUT,
        normalize_target as gazebo_normalize_target,
        send_start_command as gazebo_send_start_command,
    )
    try:
        from car_test_client import run_gazebo_task as gazebo_run_task
    except Exception:
        gazebo_run_task=None
    GAZEBO_SIM_IMPORT_ERROR=None
except Exception as e:
    GAZEBO_DEFAULT_SIM_PC_IP="192.168.0.50"
    GAZEBO_DEFAULT_SIM_PC_PORT=8888
    GAZEBO_DEFAULT_RESULT_TIMEOUT=780.0
    gazebo_normalize_target=None
    gazebo_run_task=None
    gazebo_send_start_command=None
    GAZEBO_SIM_IMPORT_ERROR=e

# 仿真电脑地址可在现场用环境变量覆盖
GAZEBO_DEFAULT_SIM_PC_IP = os.environ.get('SIM_PC_IP', GAZEBO_DEFAULT_SIM_PC_IP)
GAZEBO_DEFAULT_SIM_PC_PORT = int(os.environ.get('SIM_PC_PORT', GAZEBO_DEFAULT_SIM_PC_PORT))

HFOV=math.radians(60)
WEIGHTS=os.environ.get('SIGN_WEIGHTS', os.path.join(YOLO_ROOT,'weights/sign_pc_v4_compat.pt'))
CAM_ID=0;FLIP=1;W,H=640,480;IMGSZ=320;CONF=0.75;GAMMA=1.0
CAM_CONTRAST=80;CAM_SATURATION=50;CAM_HUE=0;CAM_GAMMA=100;CAM_SHARPNESS=50
TARGET=None;TARGET2=None;CN={0:'日用品',1:'电子',2:'食品'};visited=set();task=0
# 子任务1/二维码区到生产区之间的预导航点；PoseStamped z固定为0，yaw=-90°。
PRE_NAV_PT=(-1,-1,-math.pi/2)
NAV_PTS=[(-1,-2.25,-math.pi/2),(0.5,-2.25,0),(1.5,-2.25,0)];nav_i=0
PRE_NAV_HOLD_S=0.0
# 子任务3结束到红绿灯巡线入口之间的定位缓冲点。
# 到点后只按当前位姿重发AMCL，不用固定(-90deg)强行覆盖，再小幅摆头并回正。
TRAFFIC_GUIDE_ENABLED=True
TRAFFIC_GUIDE_PT=(0.23,-3.00,-math.pi/2)
TRAFFIC_GUIDE_NAV_TIMEOUT=60.0
TRAFFIC_GUIDE_POS_TOL=0.08
TRAFFIC_GUIDE_SETTLE_S=1.0
TRAFFIC_GUIDE_YAW_TOL_DEG=5.0
SEARCH_W=0.28
ROT_HOLD_S=0.75
C4_CMD_HOLD_S=0.45
BACK_CLEAR_M=0.50
CHECK_BACK_NEAR_M=0.47
CHECK_BACK_HOLD_S=0.45
C4_WORK_MIN=0.46
C4_WORK_MAX=0.55
C4_LAT_SPEED=0.05
C4_SCAN_SPEED=0.05
C4_CENTER_RZ_DEADBAND=0.075
C4_CENTER_HOLD_S=0.60
C4_CENTER_REVERSE_TIMEOUT=8.0
C4_CENTER_BACKOFF_S=0.70
C4_CENTER_BACKOFF_SPEED=0.12
C4_VISUAL_REVERT_WALL=math.radians(12.0)
C4_VISUAL_VISIBLE_REVERT_WALL=math.radians(22.0)
C4_FINE_SHIFT_SEQUENCE=(0.10,-0.10,0.15,-0.15,0.20,-0.20)
C4_FINE_SHIFT_TOL_M=0.015
C4_FINE_SHIFT_TIMEOUT_PAD_S=0.80
C4_RECOVER_MAX_M=0.30
C4_RECOVER_ROTATE_S=12.0
C4_LOST_RECOVER_SWITCH_S=2.5
C4_WALL_COARSE=math.radians(12.0)
C4_WALL_FINE=0.05
C4_WALL_FINE_HOLD_S=0.50
C4_WALL_ACCEPT_AFTER_TIMEOUT=math.radians(12.0)
C4_TARGET_NEAR_M=0.34
C4_EMERGENCY_NEAR_M=0.34
C4_PRE_CENTER_LAT_SPEED=0.06
C4_FINE_LAT_SPEED=0.055
C4_VISUAL_CENTER_LAT_FAST=0.09
W_TARGET_REACHED_M=0.18
W_TARGET_MIN_WAIT_S=0.5
W_TARGET_MAX_WAIT_S=8.0
C4_VERTICAL_LOST_GRACE_S=1.5
C4_PRE_CENTER_SHIFT_BASE_S=0.30
C4_PRE_CENTER_SHIFT_GAIN_S=0.045
C4_PRE_CENTER_SHIFT_MAX_S=0.90
C4_PRE_CENTER_SHIFT_REF_DEG=3.0
C4_WALL_FINE_TIMEOUT=2.20
C4_FINE_FORCE_BASE_S=0.18
C4_FINE_FORCE_GAIN_S=1.25
C4_FINE_FORCE_MAX_S=2.40
C4_WALL_FORCE=0.32
C4_WALL_ALIGN_TIMEOUT=1.8
C4_WALL_FORCE_TIMEOUT=4.0
C4_WALL_COARSE_TIMEOUT_ACCEPT=math.radians(18.0)
C4_WALL_LOCK_JUMP=math.radians(25.0)
C4_WALL_LOCK_REJECT_DELTA=math.radians(25.0)
C4_WALL_LOCK_REJECT_RAW=math.radians(25.0)
C4_WALL_FILTER_ALPHA=0.35
C4_WALL_FORCE_ROT_SPEED=0.12
C4_WALL_ROT_SPEED=0.10
C4_FINE_ROT_SPEED=0.12
C4_FINE_MIN_ROT_SPEED=0.12
C4_FINE_DIVERGE_MIN=math.radians(5.0)
C4_FINE_DIVERGE_STEP=math.radians(2.0)
C4_FINE_DIVERGE_RESET=math.radians(3.0)
C4_FINAL_SPEED=0.12
C4_COARSE_TURN_INVERT=-1
C4_LAT_OUTPUT_INVERT=1
C4_DEBUG_WAIT_S=0.0
LARGE_FALLBACK_OFFSET_M=0.18
LARGE_FALLBACK_ORDER=(2,1,0)
LARGE_FALLBACK_ENABLED=False
ALIGN_LAT_SPEED=0.03
ALIGN_BACK_SPEED=0.04
TRAFFIC_SCRIPT='line_follower_traffic_with_avoid.py'
TRAFFIC_ARGS=[]
SIM_PC_IP=GAZEBO_DEFAULT_SIM_PC_IP
SIM_PC_PORT=GAZEBO_DEFAULT_SIM_PC_PORT
# 现实车等待仿真端完成结果的默认超时：13分钟。
SIM_RESULT_TIMEOUT=780.0
SIM_WAIT_RESULT=True
SKIP_SIM=False
_SIM_LAST_RESULT=None
_SIM_LAST_DONE=False
_SIM_LAST_ERROR=''
# 由队友从子任务1/二维码/大模型模块写入；当前生产区代码只负责使用，不自行推断货品名称。
# TODO: 子任务1自己的推理结果播报应在二维码/大模型模块完成：
# voice_broadcast('SUBTASK1_RESULT', '取得...仿真环境中取得...', ...)
CARGO_NAME=''
SIM_CARGO_NAME=''
CARGO_WAREHOUSE=''
SIM_CARGO_WAREHOUSE=''
WAIT_HANDOFF_FILE=''
WAIT_HANDOFF_TIMEOUT=0.0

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


def voice_broadcast(event,text='',**payload):
    """语音播报接口。

    event建议使用：
      SUBTASK1_RESULT       子任务1筛选结果
      SUBTASK2_PARK_SUCCESS 第一次厂牌停车完成
      SUBTASK3_SIM_DONE    仿真任务完成
      SUBTASK4_DECISION    交通灯路径决策
      SUBTASK5_DONE        最终任务完成
    text为待播报文本，payload可携带item/warehouse等结构化字段。
    """
    print(f"\n[VOICE_HOOK] event={event} text={text!r} payload={payload}")
    return speak(text)

def reality_warehouse_name(category):
    """Return the warehouse wording required by the reality-stage broadcast."""
    if category == 1:
        return '电子产品生产车间'
    return f"{CN.get(category,'未知')}加工车间"

def _sim_target_class(target=None,warehouse=''):
    if target in CN:
        candidate=CN[target]
    else:
        candidate=str(target or '').strip()
    if not candidate and warehouse:
        candidate=str(warehouse).replace('加工车间','').replace('产品生产车间','').replace('生产车间','').strip()
    if gazebo_normalize_target is not None:
        return gazebo_normalize_target(candidate)
    return candidate if candidate in ('食品','日用品','电子') else None


def sim_send_ready(item='',warehouse='',target=None,**payload):
    """发送仿真启动命令，并按 car_test_client.py 的 TCP 协议等待 RESULT。"""
    global _SIM_LAST_RESULT,_SIM_LAST_DONE,_SIM_LAST_ERROR
    _SIM_LAST_RESULT=None;_SIM_LAST_DONE=False;_SIM_LAST_ERROR=''
    if SKIP_SIM:
        print("\n[SIM_HOOK] 跳过仿真占位，直接进入红绿灯巡线")
        _SIM_LAST_DONE=True
        return True
    target_class=_sim_target_class(target,warehouse)
    print(f"\n[SIM_HOOK] ready item={item!r} warehouse={warehouse!r} target={target} sim_class={target_class!r} payload={payload}")
    if target_class is None:
        _SIM_LAST_ERROR='无效仿真目标类别'
        rospy.logerr("[SIM_HOOK] 无效仿真目标类别: target=%s warehouse=%s", str(target), str(warehouse))
        return False
    if gazebo_send_start_command is None:
        _SIM_LAST_ERROR='无法导入car_test_client.py'
        rospy.logerr("[SIM_HOOK] 无法导入car_test_client.py: %s", str(GAZEBO_SIM_IMPORT_ERROR))
        return False
    try:
        rospy.loginfo("[SIM_HOOK] 连接仿真PC %s:%s，发送 START_GAZEBO---%s",
                      SIM_PC_IP,SIM_PC_PORT,target_class)
        if SIM_WAIT_RESULT and gazebo_run_task is not None:
            result=gazebo_run_task(
                sim_pc_ip=SIM_PC_IP,
                port=SIM_PC_PORT,
                target_class=target_class,
                result_timeout=SIM_RESULT_TIMEOUT)
        else:
            result=gazebo_send_start_command(
                sim_pc_ip=SIM_PC_IP,
                port=SIM_PC_PORT,
                wait_result=SIM_WAIT_RESULT,
                result_timeout=SIM_RESULT_TIMEOUT,
                target_class=target_class)
        _SIM_LAST_RESULT=result
        ack=str(result.get('ack',''))
        result_line=result.get('result')
        result_text=result.get('result_text')
        error=result.get('error') if isinstance(result,dict) else None
        rospy.loginfo("[SIM_HOOK] 仿真PC ACK: %s", ack)
        if result_line:
            rospy.loginfo("[SIM_HOOK] 仿真PC RESULT: %s", str(result_line))
        if error:
            rospy.logwarn("[SIM_HOOK] 仿真客户端错误: %s", str(error))
        if SIM_WAIT_RESULT and isinstance(result,dict) and result.get('ok') is False:
            _SIM_LAST_ERROR='仿真任务失败: {}'.format(result.get('result_text') or error or result_line or 'UNKNOWN')
            rospy.logwarn("[SIM_HOOK] %s", _SIM_LAST_ERROR)
            return False
        if ack.startswith('RUNNING'):
            _SIM_LAST_ERROR='仿真服务端返回RUNNING，未收到本次任务完成RESULT'
            rospy.logwarn("[SIM_HOOK] %s", _SIM_LAST_ERROR)
            return False
        if result_line and str(result_line).startswith('ERROR'):
            _SIM_LAST_ERROR=str(result_line)
            rospy.logerr("[SIM_HOOK] 仿真服务端返回错误: %s", _SIM_LAST_ERROR)
            return False
        if SIM_WAIT_RESULT and result_text and not str(result_text).startswith('SUCCESS:'):
            _SIM_LAST_ERROR='仿真任务未成功: {}'.format(result_text)
            rospy.logwarn("[SIM_HOOK] %s", _SIM_LAST_ERROR)
            return False
        if SIM_WAIT_RESULT and not result_text:
            _SIM_LAST_ERROR='已发送启动命令，但没有收到RESULT'
            rospy.logwarn("[SIM_HOOK] %s", _SIM_LAST_ERROR)
            return False
        _SIM_LAST_DONE=True
        return True
    except Exception as e:
        _SIM_LAST_ERROR=str(e)
        rospy.logerr("[SIM_HOOK] 仿真通信失败: %s", _SIM_LAST_ERROR)
        return False

def sim_wait_done(timeout_s=None,**payload):
    """返回仿真完成状态。

    子任务3要求：ready发出后，实体车必须等待仿真系统完成反馈；
    收到反馈后才能播报“仿真任务已完成...”并继续子任务4/5。
    car_test_client.py 需要在同一个 TCP 连接里等待 RESULT，所以实际等待已在
    sim_send_ready() 中完成，这里只读取缓存结果。
    """
    print(f"\n[SIM_HOOK] wait_done timeout_s={timeout_s} payload={payload}")
    if _SIM_LAST_DONE:
        if _SIM_LAST_RESULT and _SIM_LAST_RESULT.get('result_text'):
            rospy.loginfo("[SIM_HOOK] 仿真完成反馈: %s",
                          str(_SIM_LAST_RESULT.get('result_text')))
        return True
    if _SIM_LAST_ERROR:
        rospy.logwarn("[SIM_HOOK] 仿真未完成: %s", _SIM_LAST_ERROR)
    return False

def run_subtask3_simulation(item_name,warehouse_name,target=None):
    """子任务3仿真协同占位流程。

    调用位置：实体车已经停到仿真货品对应厂牌停车框后。
    后续接入时，队友只需要替换sim_send_ready/sim_wait_done/voice_broadcast内部实现。
    """
    if not sim_send_ready(item=item_name,warehouse=warehouse_name,target=target):
        print("\n[SIM_HOOK] 仿真ready/启动失败，暂不播报SUBTASK3_SIM_DONE")
        return False
    done=sim_wait_done(item=item_name,warehouse=warehouse_name,target=target)
    if done:
        voice_broadcast(
            'SUBTASK3_SIM_DONE',
            f'仿真任务已完成，已将{item_name}放入{warehouse_name}',
            item=item_name,
            warehouse=warehouse_name,
            target=target,
        )
    else:
        print("\n[SIM_HOOK] 仿真反馈未接入或未完成，暂不播报SUBTASK3_SIM_DONE")
    return done


def fallback_after_sim_failure(label,reason):
    """Keep the real-car flow alive when the simulation side fails."""
    reason=reason or _SIM_LAST_ERROR or 'UNKNOWN'
    print(f"\n[HANDOFF][FALLBACK] 仿真未确认完成({label}): {reason}")
    print("\n[HANDOFF][FALLBACK] 按比赛兜底继续：原地AMCL当前位姿矫正 → 进入红绿灯巡线")
    publish_current_initial_pose(f'after-subtask3-{label}-fallback',1.0)
    try:clr()
    except Exception as e:print(f"\n[INITIALPOSE][WARN] 仿真失败兜底清costmap失败: {e}")
    return True


def fallback_to_traffic_after_stage_failure(label,reason=''):
    """Skip the failed production/simulation parking stage and keep later tasks alive."""
    reason=reason or 'UNKNOWN'
    print(f"\n[HANDOFF][GLOBAL_FALLBACK] {label}: {reason}")
    print("\n[HANDOFF][GLOBAL_FALLBACK] 跳过当前停车/仿真阶段 → 原地AMCL当前位姿矫正 → 进入红绿灯巡线")
    publish_current_initial_pose(f'after-{label}-traffic-fallback',1.0)
    try:clr()
    except Exception as e:print(f"\n[INITIALPOSE][WARN] 全局兜底清costmap失败: {e}")
    return True


def launch_traffic_line_stage():
    """子任务4/5启动接口：红绿灯识别 + 巡线。"""
    script = TRAFFIC_SCRIPT
    if not os.path.isabs(script):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), script)
    if not os.path.exists(script):
        print(f"\n[HANDOFF] 未找到红绿灯巡线脚本: {script}")
        return False
    cmd = [sys.executable, script] + TRAFFIC_ARGS
    print(f"\n[HANDOFF] 子任务3完成 → 启动子任务4/5: {' '.join(cmd)}")
    try:
        gc.collect()
        os.execv(sys.executable, cmd)
        return True
    except Exception as e:
        print(f"\n[HANDOFF] 进程替换失败，改用子进程启动: {e}")
        try:
            return subprocess.call(cmd) == 0
        except Exception as ee:
            print(f"\n[HANDOFF] 启动红绿灯巡线失败: {ee}")
            return False

def append_traffic_initialpose_args(mx,my,myaw,label):
    TRAFFIC_ARGS.extend([
        '--initialpose-x',str(mx),
        '--initialpose-y',str(my),
        '--initialpose-yaw-deg',str(math.degrees(myaw)),
        '--initialpose-label',label,
    ])
    print(f"\n[HANDOFF] 传递红绿灯启动定位: ({mx:.2f},{my:.2f},{math.degrees(myaw):.0f}deg) label={label}")

def _text_value(value):
    if value is None:
        return ''
    if isinstance(value, bytes):
        return value.decode('utf-8','ignore')
    return str(value)

def _int_category(value,current=None):
    try:
        iv=int(value)
    except Exception:
        return current
    return iv if iv in CN else current

def apply_handoff_payload(payload,source=''):
    """Read 子任务1 results from a handoff JSON file without changing YOLO logic."""
    global TARGET,TARGET2,CARGO_NAME,SIM_CARGO_NAME,CARGO_WAREHOUSE,SIM_CARGO_WAREHOUSE
    if not isinstance(payload,dict):
        print(f"\n[HANDOFF][WARN] 交接内容不是JSON对象: {source}")
        return False
    TARGET=_int_category(payload.get('target'),TARGET)
    TARGET2=_int_category(payload.get('target2'),TARGET2)
    CARGO_NAME=_text_value(payload.get('cargo_name')) or CARGO_NAME
    SIM_CARGO_NAME=_text_value(payload.get('sim_cargo_name')) or SIM_CARGO_NAME
    CARGO_WAREHOUSE=_text_value(payload.get('cargo_warehouse')) or CARGO_WAREHOUSE
    SIM_CARGO_WAREHOUSE=_text_value(payload.get('sim_cargo_warehouse')) or SIM_CARGO_WAREHOUSE
    print(
        f"\n[HANDOFF] 已读取交接结果 source={source} "
        f"target={TARGET}:{CN.get(TARGET)} target2={TARGET2}:{CN.get(TARGET2)} "
        f"cargo={CARGO_NAME!r} sim_cargo={SIM_CARGO_NAME!r}"
    )
    return True

def read_handoff_file(path):
    try:
        with open(path,'r') as f:
            payload=json.load(f)
        return apply_handoff_payload(payload,path)
    except Exception as e:
        print(f"\n[HANDOFF][WARN] 读取交接文件失败 {path}: {e}")
        return False

def wait_for_handoff_file_if_needed():
    if not WAIT_HANDOFF_FILE:
        return True
    if os.path.exists(WAIT_HANDOFF_FILE):
        return read_handoff_file(WAIT_HANDOFF_FILE)
    if WAIT_HANDOFF_TIMEOUT<=0:
        print(f"\n[HANDOFF][WARN] 未找到交接文件，继续使用命令行/环境变量: {WAIT_HANDOFF_FILE}")
        return True
    print(f"\n[HANDOFF] 等待子任务1交接文件: {WAIT_HANDOFF_FILE}")
    deadline=time.time()+WAIT_HANDOFF_TIMEOUT
    while not rospy.is_shutdown() and time.time()<deadline:
        if os.path.exists(WAIT_HANDOFF_FILE):
            return read_handoff_file(WAIT_HANDOFF_FILE)
        time.sleep(0.2)
    print(f"\n[HANDOFF][ERROR] 等待交接文件超时 {WAIT_HANDOFF_TIMEOUT:.1f}s: {WAIT_HANDOFF_FILE}")
    return False

scan=None;gp=None;pub=None;initialpose_pub=None;amcl_yaw=None;car_x=0;car_y=0;car_yaw_r=0;fp_ok=False;fp_ts=0.0;tgt_mx=0;tgt_my=0
amcl_x=0.0;amcl_y=0.0;amcl_ok=False;amcl_ts=0.0;fp_frame=''
amcl_fp_x=0.0;amcl_fp_y=0.0;amcl_fp_yaw=0.0;amcl_fp_ok=False
PARK_X_MIN,PARK_X_MAX=-1.95,2.45
PARK_Y_MIN,PARK_Y_MAX=-2.95,-1.55
PARK_EDGE_MARGIN=0.10
FIXED_WALL_MARGIN=0.25
FIXED_WALL_OFF=0.52
# 逆透视矩阵（img_dist.py 标定，640x480）
CH_UM=[[-11.050046,7.440258,-486.989935],[-0.551142,6.350053,-6001.596753],[-0.001201,0.023413,-21.651290]]
CALIB_W,CALIB_H=640,480
def solve_pt(mat):
    a1,b1,c1=mat[0],mat[1],-mat[2];a2,b2,c2=mat[3],mat[4],-mat[5]
    d=b1*a2-b2*a1
    if abs(d)<1e-6:return 0.0,0.0
    return (b1*c2-b2*c1)/d,(c1*a2-c2*a1)/d
def img2car(px,py):
    sx=CALIB_W/W;sy=CALIB_H/H;xc=px*sx;yc=py*sy
    m=[CH_UM[2][0]*yc-CH_UM[1][0],CH_UM[2][1]*yc-CH_UM[1][1],CH_UM[2][2]*yc-CH_UM[1][2],CH_UM[2][0]*xc-CH_UM[0][0],CH_UM[2][1]*xc-CH_UM[0][1],CH_UM[2][2]*xc-CH_UM[0][2]]
    cx,cy=solve_pt(m);rx=((cx-600)*0.6)/100;ry=((900-cy)*0.6+18)/100
    return math.atan2(rx,ry),math.sqrt(rx*rx+ry*ry)
def find_ground(img,px,py):
    """cs715方式：Otsu二值化+下扫描找地面接触点"""
    gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    _,bi=cv2.threshold(gray,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
    if bi[int(py)][int(px)]==0:return px,py
    for y in range(int(py),H,1):
        if bi[y][int(px)]==0:return px,float(y)
    return px,py  # 没找到就用原值

def sc(msg):global scan;scan=msg
def wait_for_scan_ready(label='scan',timeout_s=5.0):
    deadline=time.time()+timeout_s
    while not rospy.is_shutdown() and time.time()<deadline:
        if scan is not None and getattr(scan,'ranges',None):
            print(f"\n[SCAN] {label} ready ranges={len(scan.ranges)}")
            return True
        time.sleep(0.05)
    print(f"\n[SCAN][WARN] {label} no scan within {timeout_s:.1f}s, send goal anyway")
    return False
def wait_for_pose_ready(label='pose',timeout_s=8.0):
    deadline=time.time()+timeout_s
    last_log=0.0
    while not rospy.is_shutdown() and time.time()<deadline:
        pose=current_map_pose()
        if pose is not None:
            px,py,pyaw,src,age=pose
            print(f"\n[POSE] {label} ready src={src} pose=({px:.2f},{py:.2f},{math.degrees(pyaw):.0f}deg) age={age:.1f}s")
            return True
        now=time.time()
        if now-last_log>1.0:
            age=(now-amcl_ts) if amcl_ok else 999.0
            print(f"\r[POSE] {label} waiting amcl_age={age:.1f}s fp={fp_frame!r}...",end="")
            last_log=now
        time.sleep(0.05)
    print(f"\n[POSE][WARN] {label} no fresh AMCL/odom pose within {timeout_s:.1f}s, continue with pre-nav")
    return False
def fpcb(msg):
    global car_x,car_y,car_yaw_r,fp_ok,fp_ts,fp_frame
    p=msg.polygon.points
    car_x=(p[0].x+p[1].x+p[2].x+p[3].x)/4.0
    car_y=(p[0].y+p[1].y+p[2].y+p[3].y)/4.0
    car_yaw_r=math.atan2(p[1].y-p[2].y,p[1].x-p[2].x);fp_ok=True;fp_ts=time.time()
    fp_frame=getattr(msg.header,'frame_id','') or ''
def apcb(msg):
    global amcl_x,amcl_y,amcl_yaw,amcl_ok,amcl_ts,amcl_fp_x,amcl_fp_y,amcl_fp_yaw,amcl_fp_ok
    amcl_x=msg.pose.pose.position.x
    amcl_y=msg.pose.pose.position.y
    q=msg.pose.pose.orientation
    amcl_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if fp_ok and fp_frame=='odom':
        amcl_fp_x=car_x;amcl_fp_y=car_y;amcl_fp_yaw=car_yaw_r;amcl_fp_ok=True
    amcl_ok=True;amcl_ts=time.time()
def norm_ang(a):
    return (a+math.pi)%(2*math.pi)-math.pi
def current_map_pose():
    """Return map pose from fresh AMCL or AMCL anchor plus current odom delta."""
    now=time.time()
    if amcl_ok and amcl_yaw is not None and now-amcl_ts<1.0:
        return amcl_x,amcl_y,amcl_yaw,'AMCL',now-amcl_ts
    if (amcl_ok and amcl_yaw is not None and amcl_fp_ok and fp_ok and
            fp_frame=='odom' and now-fp_ts<0.5):
        th=amcl_yaw-amcl_fp_yaw
        dx=car_x-amcl_fp_x;dy=car_y-amcl_fp_y
        mx=amcl_x+dx*math.cos(th)-dy*math.sin(th)
        my=amcl_y+dx*math.sin(th)+dy*math.cos(th)
        myaw=norm_ang(car_yaw_r+th)
        return mx,my,myaw,'AMCL+ODOM',now-amcl_ts
    return None
def clr():rospy.wait_for_service('/move_base/clear_costmaps',timeout=rospy.Duration(2));rospy.ServiceProxy('/move_base/clear_costmaps',Empty)()
cancel_pub=None
def cancel_mb():
    global cancel_pub
    if cancel_pub is None:
        cancel_pub=rospy.Publisher('/move_base/cancel',GoalID,queue_size=1)
        end_t=time.time()+1.0
        while not rospy.is_shutdown() and cancel_pub.get_num_connections()==0 and time.time()<end_t:
            rospy.sleep(0.02)
    msg=GoalID()
    for _ in range(3):
        cancel_pub.publish(msg)  # 取消所有move_base目标，释放/cmd_vel
        rospy.sleep(0.05)
def snd_map(mx,my,myaw=None):
    global gp
    if gp is None:gp=rospy.Publisher('/move_base_simple/goal',PoseStamped,queue_size=1);rospy.sleep(0.5)
    g=PoseStamped();g.header.frame_id='map';g.header.stamp=rospy.Time.now()
    g.pose.position.x=mx;g.pose.position.y=my
    if myaw is not None:g.pose.orientation.z=math.sin(myaw/2);g.pose.orientation.w=math.cos(myaw/2)
    else:g.pose.orientation.w=1.0
    gp.publish(g)

def publish_initial_pose(mx,my,myaw,label='',settle_s=1.0):
    """Reset AMCL estimate at known/accepted map pose, then give AMCL a short settle window."""
    global initialpose_pub
    if initialpose_pub is None:
        initialpose_pub=rospy.Publisher('/initialpose',PoseWithCovarianceStamped,queue_size=1)
        rospy.sleep(0.3)
    tag=label or 'reset'
    print(f"\n[INITIALPOSE][SEND] {tag} target=({mx:.2f},{my:.2f},{math.degrees(myaw):.0f}deg) settle={settle_s:.1f}s")
    msg=PoseWithCovarianceStamped()
    msg.header.frame_id='map';msg.header.stamp=rospy.Time.now()
    msg.pose.pose.position.x=mx;msg.pose.pose.position.y=my
    msg.pose.pose.orientation.z=math.sin(myaw/2.0);msg.pose.pose.orientation.w=math.cos(myaw/2.0)
    # x/y/yaw covariance kept moderate: enough to re-anchor AMCL without pretending perfect localization.
    msg.pose.covariance[0]=0.04
    msg.pose.covariance[7]=0.04
    msg.pose.covariance[35]=math.radians(8.0)**2
    for _ in range(3):
        initialpose_pub.publish(msg)
        rospy.sleep(0.05)
    if settle_s and settle_s>0:
        rospy.sleep(settle_s)
    pose=current_map_pose()
    if pose is None:
        print(f"\n[INITIALPOSE][VERIFY] {tag} published=Y adjusted=UNKNOWN reason=no-fresh-pose")
    else:
        cx,cy,cyaw,src,age=pose
        dist=math.hypot(cx-mx,cy-my)
        yaw_err=abs(norm_ang(cyaw-myaw))
        ok=(dist<0.35 and yaw_err<math.radians(20.0))
        print(f"\n[INITIALPOSE][VERIFY] {tag} published=Y adjusted={'Y' if ok else 'CHECK'} src={src} pose=({cx:.2f},{cy:.2f},{math.degrees(cyaw):.0f}deg) err={dist:.2f}m yaw_err={math.degrees(yaw_err):.1f}deg age={age:.1f}s")

def publish_current_initial_pose(label='',settle_s=1.0):
    pose=current_map_pose()
    if pose is None:
        print(f"\n[INITIALPOSE][SKIP] {label or 'current'} published=N reason=no-fresh-AMCL/odom-pose")
        return False
    mx,my,myaw,src,age=pose
    print(f"\n[INITIALPOSE][POSE] {label or 'current'} use_current=Y src={src} pose=({mx:.2f},{my:.2f},{math.degrees(myaw):.0f}deg) age={age:.1f}s")
    publish_initial_pose(mx,my,myaw,label or f'current-{src}',settle_s)
    return True

def publish_stop_cmd(count=8,hz=25):
    if pub is None:return
    rate=rospy.Rate(hz)
    stop=Twist()
    for _ in range(count):
        if rospy.is_shutdown():break
        pub.publish(stop)
        rate.sleep()

def traffic_guide_pulse(angular_z,duration_s,label=''):
    if pub is None:return
    print(f"\n[TRAFFIC_GUIDE] 摆头 {label} wz={angular_z:.2f} duration={duration_s:.2f}s")
    rate=rospy.Rate(25)
    end_t=time.time()+duration_s
    tw=Twist();tw.angular.z=angular_z
    while not rospy.is_shutdown() and time.time()<end_t:
        pub.publish(tw)
        rate.sleep()
    publish_stop_cmd(count=4,hz=25)
    rospy.sleep(0.05)

def traffic_guide_correct_yaw(target_yaw,tolerance_deg=5.0,timeout_s=6.0):
    if pub is None:return False
    tol=math.radians(tolerance_deg)
    deadline=time.time()+timeout_s
    rate=rospy.Rate(25)
    last_log=0.0
    while not rospy.is_shutdown() and time.time()<deadline:
        pose=current_map_pose()
        if pose is None:
            if time.time()-last_log>0.8:
                print("\r[TRAFFIC_GUIDE] 等待位姿用于回正...",end="")
                last_log=time.time()
            rate.sleep()
            continue
        _,_,yaw,src,age=pose
        err=norm_ang(target_yaw-yaw)
        if abs(err)<=tol:
            publish_stop_cmd(count=8,hz=25)
            print(f"\n[TRAFFIC_GUIDE] 回正完成 target={math.degrees(target_yaw):.0f}deg current={math.degrees(yaw):.1f}deg err={math.degrees(err):.1f}deg src={src} age={age:.1f}s")
            return True
        speed=max(0.08,min(0.22,abs(err)*0.7))
        tw=Twist();tw.angular.z=speed if err>0 else -speed
        pub.publish(tw)
        if time.time()-last_log>0.8:
            print(f"\r[TRAFFIC_GUIDE] 回正 target={math.degrees(target_yaw):.0f}deg current={math.degrees(yaw):.1f}deg err={math.degrees(err):.1f}deg",end="")
            last_log=time.time()
        rate.sleep()
    publish_stop_cmd(count=8,hz=25)
    print(f"\n[TRAFFIC_GUIDE][WARN] 回正超时，继续进入红绿灯脚本")
    return False

def prepare_traffic_handoff_via_guide():
    """Navigate to a fixed guide point, refresh AMCL using current pose, then hand off."""
    if not TRAFFIC_GUIDE_ENABLED:
        return True
    gx,gy,gyaw=TRAFFIC_GUIDE_PT
    print(f"\n[TRAFFIC_GUIDE] 前往红绿灯入口引导点 ({gx:.2f},{gy:.2f},{math.degrees(gyaw):.0f}deg)")
    try:clr()
    except Exception as e:print(f"\n[TRAFFIC_GUIDE][WARN] 引导点前清costmap失败: {e}")
    try:
        snd_map(gx,gy,gyaw)
    except Exception as e:
        print(f"\n[TRAFFIC_GUIDE][WARN] 引导点目标发送失败: {e}")
        return False
    deadline=time.time()+TRAFFIC_GUIDE_NAV_TIMEOUT
    rate=rospy.Rate(10)
    stable=0
    arrived=False
    last_log=0.0
    while not rospy.is_shutdown() and time.time()<deadline:
        pose=current_map_pose()
        if pose is None:
            if time.time()-last_log>1.0:
                print("\r[TRAFFIC_GUIDE] 导航中，等待位姿...",end="")
                last_log=time.time()
            rate.sleep()
            continue
        px,py,pyaw,src,age=pose
        dist=math.hypot(px-gx,py-gy)
        if dist<=TRAFFIC_GUIDE_POS_TOL:
            stable+=1
            if stable>=5:
                arrived=True
                break
        else:
            stable=0
        if time.time()-last_log>1.0:
            print(f"\r[TRAFFIC_GUIDE] dist={dist:.2f}m pose=({px:.2f},{py:.2f},{math.degrees(pyaw):.0f}deg) src={src}",end="")
            last_log=time.time()
        rate.sleep()
    try:cancel_mb()
    except Exception:pass
    publish_stop_cmd(count=12,hz=25)
    if not arrived:
        print(f"\n[TRAFFIC_GUIDE][WARN] 引导点未稳定到达，仍继续进入红绿灯脚本")
        return False
    print("\n[TRAFFIC_GUIDE] 引导点到达，按当前位姿重发AMCL")
    publish_current_initial_pose('before-traffic-guide-current',1.0)
    try:clr()
    except Exception as e:print(f"\n[TRAFFIC_GUIDE][WARN] 引导点AMCL后清costmap失败: {e}")
    rospy.sleep(TRAFFIC_GUIDE_SETTLE_S)
    traffic_guide_pulse(0.18,0.35,'left')
    traffic_guide_pulse(-0.18,0.70,'right')
    traffic_guide_pulse(0.18,0.35,'center')
    traffic_guide_correct_yaw(gyaw,TRAFFIC_GUIDE_YAW_TOL_DEG,6.0)
    return True

def front_wall_near(scan_msg,near=0.60,plane=0.85):
    """True only when the front obstacle looks like a wall/sign plane, not a cone."""
    if scan_msg is None or len(scan_msg.ranges)<=0:return False,0.0,0,0.0
    n=len(scan_msg.ranges);c=n//2
    inc=abs(getattr(scan_msg,'angle_increment',0.0)) or (2*math.pi/n)
    samples=[];near_pts=[];left=[];mid=[];right=[]
    for o in range(-24,25):
        d=scan_msg.ranges[(c+o)%n]
        if not(np.isfinite(d)and 0.08<d<2.0):continue
        samples.append((o,d))
        if d<plane:
            a=o*inc
            near_pts.append((d*math.cos(a),d*math.sin(a),o,d))
            if o<-8:left.append(d)
            elif o>8:right.append(d)
            else:mid.append(d)
    if not samples:return False,0.0,0,0.0
    center=[d for o,d in samples if -6<=o<=6]
    dm=sorted(center if center else [d for _,d in samples])[len(center if center else samples)//2]
    if len(near_pts)<18 or len(left)<4 or len(mid)<5 or len(right)<4:return False,dm,len(near_pts),0.0
    xs=[p[0]for p in near_pts];ys=[p[1]for p in near_pts]
    y_span=max(ys)-min(ys);x_span=max(xs)-min(xs)
    min_span=max(0.10,0.30*dm)
    wall_like=(dm>0 and dm<near and y_span>min_span and x_span<0.22)
    return wall_like,dm,len(near_pts),y_span

def c4_wall_tangent(wall_name,face_yaw=None):
    if wall_name in ('xmin','xmax'):
        return 0.0,1.0
    if wall_name in ('ymin','ymax'):
        return 1.0,0.0
    if face_yaw is not None:
        tangent_yaw=face_yaw+math.pi/2.0
        return math.cos(tangent_yaw),math.sin(tangent_yaw)
    return None

def _wall_corner_clearance(wall_name, hx, hy):
    """Prefer walls whose hit point is farther from the rectangle corner."""
    if wall_name in ('xmin', 'xmax'):
        return min(abs(hy - PARK_Y_MIN), abs(PARK_Y_MAX - hy))
    if wall_name in ('ymin', 'ymax'):
        return min(abs(hx - PARK_X_MIN), abs(PARK_X_MAX - hx))
    return 0.0

def c4_visual_side_bias(bst, flip=FLIP):
    if bst is None:
        return 0
    x=bst.get('x')
    if x is None:
        return 0
    vis_x=W-x if flip else x
    offset=vis_x-W*0.5
    if abs(offset)<=W*0.08:
        return 0
    return 1 if offset<0.0 else -1

def _wall_visual_match_score(px,py,yaw,hx,hy,vision_bias):
    if vision_bias==0:
        return 0.0
    left_dot=-(hx-px)*math.sin(yaw)+(hy-py)*math.cos(yaw)
    if abs(left_dot)<1e-6:
        return 0.5
    return 1.0 if ((left_dot>0.0)==(vision_bias>0)) else 0.0

def fixed_wall_from_pose(px,py,yaw,rz_hint=0.0,vision_bias=0):
    """Infer which rectangular production-area wall the detected sign lies on."""
    ray_yaw=norm_ang(yaw-rz_hint)
    dx=math.cos(ray_yaw);dy=math.sin(ray_yaw)
    ray_candidates=[]
    candidates=[
        ('xmin',PARK_X_MIN,math.pi),
        ('xmax',PARK_X_MAX,0.0),
        ('ymin',PARK_Y_MIN,-math.pi/2),
        ('ymax',PARK_Y_MAX,math.pi/2),
    ]
    if abs(dx)>1e-6:
        for name,xv,face_yaw in candidates[:2]:
            t=(xv-px)/dx
            y=py+t*dy
            if t>0.0 and PARK_Y_MIN-FIXED_WALL_MARGIN<=y<=PARK_Y_MAX+FIXED_WALL_MARGIN:
                ray_candidates.append((t,name,face_yaw,xv,y,_wall_corner_clearance(name,xv,y),_wall_visual_match_score(px,py,yaw,xv,y,vision_bias)))
    if abs(dy)>1e-6:
        for name,yv,face_yaw in candidates[2:]:
            t=(yv-py)/dy
            x=px+t*dx
            if t>0.0 and PARK_X_MIN-FIXED_WALL_MARGIN<=x<=PARK_X_MAX+FIXED_WALL_MARGIN:
                ray_candidates.append((t,name,face_yaw,x,yv,_wall_corner_clearance(name,x,yv),_wall_visual_match_score(px,py,yaw,x,yv,vision_bias)))
    if ray_candidates:
        best=max(ray_candidates,key=lambda v:(v[6],v[5],-v[0]))
        return best[1],best[2],best[3],best[4],best[0],'ray'
    distances=[
        (abs(px-PARK_X_MIN),'xmin',math.pi,PARK_X_MIN,py),
        (abs(px-PARK_X_MAX),'xmax',0.0,PARK_X_MAX,py),
        (abs(py-PARK_Y_MIN),'ymin',-math.pi/2,px,PARK_Y_MIN),
        (abs(py-PARK_Y_MAX),'ymax',math.pi/2,px,PARK_Y_MAX),
    ]
    _,name,face_yaw,wx,wy=min(distances,key=lambda v:v[0])
    return name,face_yaw,wx,wy,0.0,'nearest'

def fixed_wall_error(rz_hint=0.0,vision_bias=0):
    pose=current_map_pose()
    if pose is None:
        return None
    px,py,yaw,src,age=pose
    wall_name,face_yaw,wx,wy,hit_t,mode=fixed_wall_from_pose(px,py,yaw,rz_hint,vision_bias)
    err=norm_ang(face_yaw-yaw)
    return err,wall_name,face_yaw,wx,wy,src,age,mode,hit_t

def nearest_fixed_wall(px,py):
    """Select the nearest production-area wall once the car is at C4 working distance."""
    candidates=[
        (abs(px-PARK_X_MIN),'xmin',math.pi,PARK_X_MIN,py),
        (abs(px-PARK_X_MAX),'xmax',0.0,PARK_X_MAX,py),
        (abs(py-PARK_Y_MIN),'ymin',-math.pi/2,px,PARK_Y_MIN),
        (abs(py-PARK_Y_MAX),'ymax',math.pi/2,px,PARK_Y_MAX),
    ]
    return min(candidates,key=lambda v:v[0])

def fixed_wall_lateral_dir(px,py,yaw,wall_name,sign_x,sign_y):
    """Return cmd_vel linear.y direction that moves along the chosen wall toward the sign."""
    if wall_name in ('xmin','xmax'):
        tx,ty=0.0,1.0
    else:
        tx,ty=1.0,0.0
    vx=sign_x-px;vy=sign_y-py
    along=1 if vx*tx+vy*ty>=0.0 else -1
    left_x=-math.sin(yaw);left_y=math.cos(yaw)
    left_along=left_x*tx+left_y*ty
    if abs(left_along)<0.15:
        return 0
    return along if left_along>0.0 else -along

def fixed_wall_ray_hit(px,py,yaw,wall_name,rz_hint=0.0):
    """Intersect the camera ray with one already locked rectangular wall."""
    ray_yaw=norm_ang(yaw-rz_hint)
    dx=math.cos(ray_yaw);dy=math.sin(ray_yaw)
    if wall_name=='xmin':
        if abs(dx)<1e-6:return None
        t=(PARK_X_MIN-px)/dx
        hx,hy=PARK_X_MIN,py+t*dy
    elif wall_name=='xmax':
        if abs(dx)<1e-6:return None
        t=(PARK_X_MAX-px)/dx
        hx,hy=PARK_X_MAX,py+t*dy
    elif wall_name=='ymin':
        if abs(dy)<1e-6:return None
        t=(PARK_Y_MIN-py)/dy
        hx,hy=px+t*dx,PARK_Y_MIN
    elif wall_name=='ymax':
        if abs(dy)<1e-6:return None
        t=(PARK_Y_MAX-py)/dy
        hx,hy=px+t*dx,PARK_Y_MAX
    else:
        return None
    if t<=0.0:return None
    if not(PARK_X_MIN-FIXED_WALL_MARGIN<=hx<=PARK_X_MAX+FIXED_WALL_MARGIN):return None
    if not(PARK_Y_MIN-FIXED_WALL_MARGIN<=hy<=PARK_Y_MAX+FIXED_WALL_MARGIN):return None
    return hx,hy,t

def c4_offset_sign_for_cmd(yaw,wall_name,cmd_dir):
    tangent=c4_wall_tangent(wall_name)
    if tangent is None or cmd_dir==0:
        return 0
    tx,ty=tangent
    left_x=-math.sin(yaw);left_y=math.cos(yaw)
    along=left_x*tx+left_y*ty
    if abs(along)<0.15:
        return 0
    return 1 if cmd_dir*along>0.0 else -1

def c4_cmd_dir_for_offset_delta(yaw,wall_name,delta,face_yaw=None):
    tangent=c4_wall_tangent(wall_name,face_yaw)
    if tangent is None or abs(delta)<1e-4:
        return 0
    tx,ty=tangent
    return c4_cmd_dir_for_tangent(yaw,tx,ty,delta)

def c4_cmd_dir_for_tangent(yaw,tx,ty,delta):
    if abs(delta)<1e-4:
        return 0
    left_x=-math.sin(yaw);left_y=math.cos(yaw)
    along=left_x*tx+left_y*ty
    if abs(along)<0.15:
        return 0
    desired=1 if delta>0.0 else -1
    return desired if along>0.0 else -desired

def c4_pick_lat_dir(wall_lat_dir, rz, latched_dir=0):
    """Pick a stable lateral direction for C4."""
    if wall_lat_dir!=0:
        return wall_lat_dir,'wall'
    if latched_dir!=0:
        return latched_dir,'latched'
    if abs(rz)>C4_CENTER_RZ_DEADBAND:
        return (-1 if rz>0 else 1),'vision'
    return 0,'none'

def c4_pick_center_dir(wall_lat_dir, rz, latched_dir=0):
    """Pick a stable lateral direction for the visual-centering stage."""
    if abs(rz)>C4_CENTER_RZ_DEADBAND:
        return (-1 if rz>0 else 1),'vision'
    if latched_dir!=0:
        return latched_dir,'latched'
    if wall_lat_dir!=0:
        return wall_lat_dir,'wall'
    return 0,'none'

def c4_wall_lat_reliable(wall_src, wall_lat_dir):
    """Reject lateral wall directions derived from a lidar/map mismatch."""
    return wall_lat_dir!=0 and not str(wall_src).startswith('lidar/reject-')

def c4_pick_recover_cmd_dir(wall_lat_dir,last_rz,latched_cmd_dir=0):
    """Pick cmd_vel linear.y sign for recovering a lost sign after vertical alignment."""
    if abs(last_rz)>C4_CENTER_RZ_DEADBAND:
        return (1 if last_rz>0 else -1),'last_vision'
    if latched_cmd_dir!=0:
        return latched_cmd_dir,'latched'
    if wall_lat_dir!=0:
        return wall_lat_dir,'wall'
    return 0,'none'

def c4_lateral_offset_from_origin(px,py,ox,oy,oyaw):
    """Positive offset means left of the robot yaw captured at the sweep origin."""
    return -(px-ox)*math.sin(oyaw)+(py-oy)*math.cos(oyaw)

def c4_fine_shift_target(index):
    if not C4_FINE_SHIFT_SEQUENCE:
        return 0.0
    return C4_FINE_SHIFT_SEQUENCE[index%len(C4_FINE_SHIFT_SEQUENCE)]

def fallback_offset_label():
    return f"{int(round(LARGE_FALLBACK_OFFSET_M*100))}cm"

def pick_lidar_ray(scan_msg,scan_i,lo=0.20,hi=5.0):
    """Pick a valid target ray, falling back to nearby consistent rays like cs715."""
    if scan_msg is None or len(scan_msg.ranges)<=0:return None,0.0,'none'
    n=len(scan_msg.ranges)
    def get(j):
        d=scan_msg.ranges[j%n]
        return float(d) if np.isfinite(d) and lo<d<hi else None
    d0=get(scan_i)
    if d0 is not None:return scan_i%n,d0,'center'
    for direction,label in ((1,'plus'),(-1,'minus')):
        d1=get(scan_i+direction);d2=get(scan_i+2*direction);d3=get(scan_i+3*direction)
        if d1 is not None and d2 is not None and d3 is not None and abs(d3-d1)<=0.10:
            return (scan_i+2*direction)%n,d2,label+'2'
    for direction,label in ((1,'plus'),(-1,'minus')):
        d1=get(scan_i+direction);d2=get(scan_i+2*direction)
        if d1 is not None and d2 is not None and abs(d2-d1)<=0.20:
            return (scan_i+direction)%n,d1,label+'1'
    for offset in (1,-1,2,-2,3,-3):
        d=get(scan_i+offset)
        if d is not None:return (scan_i+offset)%n,d,'near'
    return None,0.0,'none'

def lbk(img,s=320,c=114):
    sh=img.shape[:2];r=min(s/sh[0],s/sh[1]);nu=int(round(sh[1]*r)),int(round(sh[0]*r))
    dw,dh=(s-nu[0])//2,(s-nu[1])//2;img=cv2.resize(img,nu,cv2.INTER_LINEAR)
    return cv2.copyMakeBorder(img,dh,dh+nu[1]%2,dw,dw+nu[0]%2,cv2.BORDER_CONSTANT,value=(c,c,c))
def startup_progress(step,total,label):
    width=28
    ratio=max(0.0,min(1.0,float(step)/float(total)))
    filled=int(width*ratio)
    bar='#'*filled+'-'*(width-filled)
    sys.stdout.write(f"\r[启动] [{bar}] {int(ratio*100):3d}% {label}")
    sys.stdout.flush()
    if step>=total:sys.stdout.write("\n")

def fmt_nav_pt(pt):
    return f"(x={pt[0]:.2f}, y={pt[1]:.2f}, z=0.00, yaw={math.degrees(pt[2]):.0f}deg)"

def main():
    global scan,pub,initialpose_pub,amcl_yaw,car_x,car_y,car_yaw_r,fp_ok,gp,nav_i,tgt_mx,tgt_my,TARGET,TARGET2,task
    startup_progress(0,8,'准备ROS节点')
    rospy.init_node('yn',anonymous=True)
    rospy.Subscriber('/scan',LaserScan,sc,queue_size=1)
    rospy.Subscriber('/move_base/local_costmap/footprint',PolygonStamped,fpcb,queue_size=1)
    rospy.Subscriber('/amcl_pose',PoseWithCovarianceStamped,apcb,queue_size=1)
    pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
    initialpose_pub=rospy.Publisher('/initialpose',PoseWithCovarianceStamped,queue_size=1)
    startup_progress(1,8,'ROS订阅已建立')

    if not wait_for_handoff_file_if_needed():
        if TARGET is not None and TARGET2 is not None and TARGET != TARGET2:
            print("\n[HANDOFF][GLOBAL_FALLBACK] 未收到有效交接文件，继续使用命令行目标兜底执行生产区")
        else:
            print("\n[HANDOFF][GLOBAL_FALLBACK] 未收到有效交接结果且目标不足，直接进入红绿灯巡线")
            fallback_to_traffic_after_stage_failure(
                'missing-handoff-before-production',
                '交接文件无效且缺少可用target/target2')
            launch_traffic_line_stage()
            return
    primary_target=TARGET
    startup_progress(2,8,'交接结果已确认')

    startup_progress(3,8,'加载YOLO模型')
    dv=torch_utils.select_device('');m=torch.load(WEIGHTS,map_location=dv)['model'].float().eval().to(dv)
    startup_progress(4,8,'YOLO模型热身')
    m(torch.zeros((1,3,IMGSZ,IMGSZ),device=dv))
    startup_progress(5,8,'打开相机')
    cap=cv2.VideoCapture(CAM_ID);cap.set(cv2.CAP_PROP_FRAME_WIDTH,W);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,H)
    cap.set(cv2.CAP_PROP_FPS,20)
    cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    # --- 相机参数全复位，防止 line_follower 的 V4L2 自动曝光残留污染 ---
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE,1)    # 手动曝光（关自动）
    cap.set(cv2.CAP_PROP_EXPOSURE,70)        # 曝光值 (50~10000)
    cap.set(cv2.CAP_PROP_BRIGHTNESS,60)       # 亮度 (-64~64)
    cap.set(cv2.CAP_PROP_CONTRAST,CAM_CONTRAST)     # 对比度，防自动曝光调低导致雾蒙蒙
    cap.set(cv2.CAP_PROP_SATURATION,CAM_SATURATION) # 饱和度
    cap.set(cv2.CAP_PROP_HUE,CAM_HUE)               # 色调
    cap.set(cv2.CAP_PROP_SHARPNESS,CAM_SHARPNESS)   # 锐度
    cap.set(cv2.CAP_PROP_GAMMA,CAM_GAMMA)
    cap.set(cv2.CAP_PROP_AUTO_WB,1)
    cap.set(cv2.CAP_PROP_AUTOFOCUS,0)
    startup_progress(6,8,'相机参数已写入')
    for _ in range(5):cap.read()
    startup_progress(7,8,'相机热身完成')
    print(f"[就绪] {dv} | target={CN.get(TARGET,'any')} | Q退出 R重置")
    print("\n[启动] YOLO与相机已就绪，等待雷达/定位链路稳定后发送预导航目标")
    wait_for_scan_ready('before-pre-nav',5.0)
    wait_for_pose_ready('before-pre-nav',8.0)
    try:
        clr()
        print("\n[启动] 预导航前clear_costmaps完成")
    except Exception as e:
        print(f"\n[启动][WARN] 预导航前clear_costmaps失败: {e}")
    rospy.sleep(0.3)
    snd_map(*PRE_NAV_PT);print(f"→ 预导航点 {fmt_nav_pt(PRE_NAV_PT)}（PoseStamped z=0.00），到达后再去导航点0 {fmt_nav_pt(NAV_PTS[0])}")
    startup_progress(8,8,'启动完成')

    st='N';fc=0;na=True;lt=0;cc=None;at=0;rn=0;lds=0;lt_s=time.time();ck_t=0;ck_ct=0;ck_too_close=False;ck_pass=0;ck_fwd=False;ck_lost_t=0;ck_wrong_t=0;sf_t=0;s_t=0;s_retry=0;s_ang=0;s_rot_t=0.0;s_last_yaw=0;s_dir=1;wrong_cnt=0;ck_wrong=0;go_nav=True;nav_cnt=0;nav_retry=0;s_too_close=False;paused=False;ds=0;last_rem=99;last_rz=0;rz=0;ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0;ck_c4_wall_f=0.0;ck_c4_pre_shift_s=0.0;ck_c4_fine_force_s=0.0;ck_c4_fine_dir=1;ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0;ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None;ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0;ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None;ck_c4_recover_target_offset=0.0;ck_c4_recover_sweep_cnt=0;ck_c4_recover_sweep_s=0.0;ck_ang=0;ck_last_yaw=0;ck_seen_target=False;ck_wrong_label=None;ck_dir=1
    ck_back_t=0.0;ck_lat_dir=0;ck_center_dir=0;ck_c4_center_mul=1
    ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0
    ck_step=0  # CHECK子步骤: 0=完整扫圈确认 1=居中/715/C4
    al_step=0  # ALIGN子步骤: 0=垂直 1=居中 2=慢爬 3=完成
    park_nav_i=-1;return_route=[];return_idx=0;returning=False;d_reason='';pre_nav_active=True;handoff_to_traffic=False
    fallback_active=False;fallback_route=[];fallback_idx=0
    ck_c4_raw_only=False;ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False;ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
    ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_rot_mul=1;ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
    ck_c4_seen_t=0.0;ck_c4_last_rz=0.0
    tw=Twist();_rot_az=0.0;_rot_active=False;_rot_ts=time.time();_rot_lock=threading.Lock();_tw_stop=threading.Event();_az_f=0.0
    _hold_x=0.0;_hold_y=0.0;_hold_z=0.0;_hold_active=False;_hold_ts=time.time()
    def _stop_rot():
        nonlocal _rot_az,_rot_active,_rot_ts,_az_f,_hold_x,_hold_y,_hold_z,_hold_active,_hold_ts
        with _rot_lock:
            _rot_az=0.0;_rot_active=False;_rot_ts=time.time();_az_f=0.0
            _hold_x=0.0;_hold_y=0.0;_hold_z=0.0;_hold_active=False;_hold_ts=time.time()
    def _set_rot(az):
        nonlocal _rot_az,_rot_active,_rot_ts,_az_f,_hold_active,_hold_ts
        if abs(az)<1e-4:
            _stop_rot();return
        with _rot_lock:
            _hold_active=False;_hold_ts=time.time()
            # 低速从0缓起时底盘可能不动；启动或换向时直接给目标角速度。
            if abs(_az_f)<1e-4 or _az_f*az<0.0:
                _az_f=az
            else:
                _az_f=0.25*_az_f+0.75*az
            _rot_az=_az_f;_rot_active=True;_rot_ts=time.time()
    def _set_hold_cmd(lx,ly,az=0.0):
        nonlocal _rot_az,_rot_active,_rot_ts,_az_f,_hold_x,_hold_y,_hold_z,_hold_active,_hold_ts
        if abs(lx)<1e-4 and abs(ly)<1e-4 and abs(az)<1e-4:
            _stop_rot();return
        with _rot_lock:
            _rot_az=0.0;_rot_active=False;_rot_ts=time.time();_az_f=0.0
            _hold_x=lx;_hold_y=ly;_hold_z=az;_hold_active=True;_hold_ts=time.time()
    def _pub_loop():
        r=rospy.Rate(30)
        while not rospy.is_shutdown() and not _tw_stop.is_set():
            cmd=None
            with _rot_lock:
                now=time.time()
                if _hold_active and now-_hold_ts<C4_CMD_HOLD_S:
                    cmd=(_hold_x,_hold_y,_hold_z)
                elif _rot_active and now-_rot_ts<ROT_HOLD_S:
                    cmd=(0.0,0.0,_rot_az)
            if cmd is not None:
                try:
                    t=Twist();t.linear.x=cmd[0];t.linear.y=cmd[1];t.angular.z=cmd[2];pub.publish(t)
                except Exception as e:
                    print(f"\n[CMD] 速度发布线程异常: {e}")
                    break
            r.sleep()
    _pub_thread=threading.Thread(target=_pub_loop);_pub_thread.daemon=True;_pub_thread.start()
    def _ui_tick(disp,st):
        cv2.putText(disp,f"{st} | excl:{visited}",(10,20),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,255,0),1)
        cv2.putText(disp,"R=reset X=excl Q=quit",(10,H-30),cv2.FONT_HERSHEY_SIMPLEX,.4,(200,200,200),1)
        cv2.imshow("YN",disp)
        return cv2.waitKey(1)&0xFF
    def _c4_wall_turn_sign(wall_used,now,stage_id,allow_flip=True,turn_invert=C4_COARSE_TURN_INVERT):
        nonlocal ck_c4_rot_mul,ck_c4_eval_abs,ck_c4_eval_t,ck_c4_eval_stage,ck_c4_bad_cnt
        base_sign=(1 if wall_used>0 else -1)*turn_invert
        if not allow_flip:
            return base_sign,False
        abs_wall=abs(wall_used)
        diverging=False
        if ck_c4_eval_stage!=stage_id or ck_c4_eval_t<=0.0:
            ck_c4_eval_stage=stage_id;ck_c4_eval_abs=abs_wall;ck_c4_eval_t=now;ck_c4_bad_cnt=0
        elif now-ck_c4_eval_t>0.45:
            if stage_id==3:
                # Fine alignment must react before the car becomes nearly
                # parallel to the sign. Two consecutive increases mean the
                # current rotation direction is making the error worse.
                if abs_wall>=C4_FINE_DIVERGE_MIN:
                    if abs_wall>ck_c4_eval_abs+C4_FINE_DIVERGE_STEP:
                        ck_c4_bad_cnt+=1
                        diverging=True
                    elif abs_wall<ck_c4_eval_abs-C4_FINE_DIVERGE_RESET:
                        ck_c4_bad_cnt=0
                    else:
                        diverging=ck_c4_bad_cnt>0
                    if ck_c4_bad_cnt>=2:
                        ck_c4_rot_mul*=-1;ck_c4_bad_cnt=0
                        print(f"\n[C4] fine发散→立即反向 mul={ck_c4_rot_mul} wall={math.degrees(wall_used):.0f}deg")
                else:
                    ck_c4_bad_cnt=0
            elif abs_wall>math.radians(12.0):
                if abs_wall>ck_c4_eval_abs+math.radians(5.0):ck_c4_bad_cnt+=1
                elif abs_wall>ck_c4_eval_abs+math.radians(2.0):ck_c4_bad_cnt+=1
                elif abs_wall<ck_c4_eval_abs-math.radians(3.0):ck_c4_bad_cnt=0
                if ck_c4_bad_cnt>=2:
                    ck_c4_rot_mul*=-1;ck_c4_bad_cnt=0
                    print(f"\n[C4] wall不收敛→翻转修正 mul={ck_c4_rot_mul} wall={math.degrees(wall_used):.0f}deg")
            ck_c4_eval_abs=abs_wall;ck_c4_eval_t=now
        return (1 if wall_used>0 else -1)*turn_invert*ck_c4_rot_mul,diverging
    def send_return_goal(i):
        snd_map(NAV_PTS[i][0],NAV_PTS[i][1],math.pi)
    def fallback_goal_pose(base_i,offset_step):
        bx,by,byaw=NAV_PTS[base_i]
        gx=bx+LARGE_FALLBACK_OFFSET_M
        gy=by+(LARGE_FALLBACK_OFFSET_M if offset_step else 0.0)
        gyaw=math.pi if returning else byaw
        return gx,gy,gyaw
    def send_fallback_goal():
        global nav_i
        base_i,offset_step=fallback_route[fallback_idx]
        nav_i=base_i
        snd_map(*fallback_goal_pose(base_i,offset_step))
    def start_large_fallback(reason):
        global nav_i
        nonlocal fallback_active,fallback_route,fallback_idx,st,na,go_nav
        nonlocal lt_s,lds,nav_retry,nav_cnt,s_retry,s_ang,s_rot_t,ck_wrong
        if not LARGE_FALLBACK_ENABLED:
            fallback_active=False;fallback_route=[];fallback_idx=0
            print(f"\n[FALLBACK] 扩展兜底导航已禁用：{reason}")
            return False
        if fallback_active:
            return False
        fallback_route=[(base_i,offset_step)
                        for base_i in LARGE_FALLBACK_ORDER
                        for offset_step in (0,1)]
        fallback_idx=0
        fallback_active=True
        nav_retry=0;nav_cnt=0;ck_wrong=0
        s_retry=0;s_ang=0;s_rot_t=0.0
        st='N';na=True;go_nav=True;lt_s=time.time();lds=0
        send_fallback_goal()
        base_i,offset_step=fallback_route[fallback_idx]
        gx,gy,gyaw=fallback_goal_pose(base_i,offset_step)
        axis='X+' if offset_step==0 else 'Y+'
        print(f"\n[FALLBACK] {reason} -> 导航点{base_i} {axis}10cm "
              f"goal=({gx:.2f},{gy:.2f},{math.degrees(gyaw):.0f}deg) "
              f"step=1/{len(fallback_route)}")
        return True
    def advance_large_fallback(reason):
        global nav_i
        nonlocal fallback_idx,st,na,go_nav,lt_s,lds,nav_retry
        nonlocal nav_cnt,s_retry,s_ang,s_rot_t
        if not fallback_active or fallback_idx+1>=len(fallback_route):
            return False
        fallback_idx+=1
        nav_retry=0;nav_cnt=0;s_retry=0;s_ang=0;s_rot_t=0.0
        st='N';na=True;go_nav=True;lt_s=time.time();lds=0
        send_fallback_goal()
        base_i,offset_step=fallback_route[fallback_idx]
        gx,gy,gyaw=fallback_goal_pose(base_i,offset_step)
        axis='X+' if offset_step==0 else 'Y+'
        print(f"\n[FALLBACK] {reason} -> 导航点{base_i} {axis}10cm "
              f"goal=({gx:.2f},{gy:.2f},{math.degrees(gyaw):.0f}deg) "
              f"step={fallback_idx+1}/{len(fallback_route)}")
        return True
    while not rospy.is_shutdown():
        ok,rw=cap.read()
        if not ok:continue
        fc+=1
        im0=rw.copy()
        im0=cv2.LUT(im0,np.array([((i/255.0)**(1.0/GAMMA))*255 for i in range(256)],dtype=np.uint8))
        if paused:
            disp=cv2.flip(im0.copy(),FLIP)
            cv2.putText(disp,"PAUSED",(10,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,255),2)
            cv2.imshow("YN",disp)
            _stop_rot();pub.publish(Twist())
            k=cv2.waitKey(1)&0xFF
            if k==ord('q'):break
            elif k==ord('p'):
                paused=False
                print("\n[继续]")
            elif k==ord('r'):
                st='S';visited.clear();na=False;rn=0;cc=None;print("\n[R] reset")
            continue
        tw=Twist()
        # ── S状态太近→先后退再旋转 ──
        if s_too_close and st=='S' and scan and len(scan.ranges)>0:
            fw,dm,fw_cnt,fw_span=front_wall_near(scan,near=0.40,plane=0.65)
            if fw:s_rot_t=0.0;s_ang=0;tw.linear.x=-0.135;print(f"\r[S] 后退 wall/front={dm:.2f}m span={fw_span:.2f}",end="")
            else:s_too_close=False;s_rot_t=time.time();s_last_yaw=car_yaw_r;s_ang=0;tw.linear.x=0;print(f"\n[S] 距离OK → 开始旋转")
            _stop_rot();pub.publish(tw)
            disp=cv2.flip(im0.copy(),FLIP)
            k=_ui_tick(disp,st)
            if k==ord('q'):break
            continue

        # ── 远距离(>1m)：YOLO认牌 + move_base导航 ──
        if st in('S','N','C','A','W') and not ck_fwd:
            lb2=lbk(im0,s=IMGSZ);lb2=lb2[:,:,::-1].transpose(2,0,1)
            lb2=np.ascontiguousarray(lb2);lb2=torch.from_numpy(lb2).float().to(dv)/255.
            lb2=lb2.unsqueeze(0)
            with torch.no_grad():pr=m(lb2)[0];pr=non_max_suppression(pr,CONF,0.45)

            bst=None
            if pr[0]is not None and len(pr[0]):
                dt=pr[0].clone();dt[:,:4]=scale_coords(lb2.shape[2:],dt[:,:4],im0.shape).round()
                for*xy,cf,cl in dt.cpu().numpy():
                    cl=int(cl);x1,y1,x2,y2=[int(v)for v in xy]
                    if cl>2 or (st=='S' and cl in visited):continue  # S过滤visited，CHECK不屏蔽
                    if bst is None or cf>bst['c']:bst={'x':(x1+x2)/2,'y':(y1+y2)/2,'c':cf,'l':cl,'b':[x1,y1,x2,y2]}

            disp=cv2.flip(im0.copy(),FLIP)

            if bst:
                cf=bst['c'];l=bst['l'];x1,y1,x2,y2=bst['b']
                fx1=W-x2;fx2=W-x1
                cv2.rectangle(disp,(fx1,y1),(fx2,y2),(0,255,0)if cf>0.7 else(0,255,255),2)
                cv2.putText(disp,f"{CN[l]} {cf:.2f}",(fx1,y1-8),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),2)

                if scan and len(scan.ranges)>0:
                    rz,re_dis=img2car(bst['x'],bst['b'][3]);last_rz=rz  # 框底边，稳定
                    # 扫±20°，找"远处平坦段落"(1-4m)作为厂牌距离
                    si=int((-rz+math.pi)*(756/(2*math.pi))+.5)%756
                    nb=[]
                    for o in range(-30,31):
                        d=scan.ranges[(si+o)%756]
                        if np.isfinite(d)and 0.2<d<5:nb.append(d)
                    ds=sorted(nb)[len(nb)//2]if len(nb)>2 else 0
                    if ds>0:
                        cv2.putText(disp,f"d:{ds:.2f}m a:{math.degrees(rz):.0f}deg",(10,H-10),cv2.FONT_HERSHEY_SIMPLEX,.35,(0,255,255),1)
                        print(f"\r[{CN[l]}] c={cf:.2f} d={ds:.2f}m st={st}",end="")
                    else:
                        print(f"\r[{CN[l]}] c={cf:.2f} d=0(雷达无数据/{len(nb)}束) st={st}",end="")

                    if st=='S':
                        if TARGET is not None and l!=TARGET:
                            if l not in visited:visited.add(l);print(f"\n>> 跳过 {CN[l]}")
                        else:
                            if ds>0 and ds<=2.0:nav_cnt+=1  # 只有近距离才累帧
                            else:nav_cnt=0  # 太远/无数据清零
                            confirm_need=1 if fallback_active else 2
                            if cf>0.6 and not na and time.time()-lt>3 and nav_cnt>=confirm_need:
                                if ds==0:
                                    k=_ui_tick(disp,st)
                                    if k==ord('q'):break
                                    continue  # 没雷达数据等下一帧
                                if ds>2.0:
                                    print(f"\n>> 远距 ds={ds:.1f}m→跳过")
                                    k=_ui_tick(disp,st)
                                    if k==ord('q'):break
                                    continue  # 太远不导航
                                if not na:
                                    try:clr()
                                    except:pass
                                    _stop_rot()
                                    gd=max(0.30,min(ds,1.2))
                                    gx=gd*math.cos(rz);gy=gd*math.sin(rz)
                                    try:
                                        ap=rospy.wait_for_message('/amcl_pose',PoseWithCovarianceStamped,timeout=1.0)
                                        cx=ap.pose.pose.position.x;cy=ap.pose.pose.position.y
                                        q=ap.pose.pose.orientation;cyaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                                        mx=cx+gx*math.cos(cyaw)-gy*math.sin(cyaw)
                                        my=cy+gx*math.sin(cyaw)+gy*math.cos(cyaw)
                                        mx=max(-1.90,min(2.40,mx));my=max(-2.90,min(-1.60,my))  # 钳制生产区
                                        returning=False;snd_map(mx,my,cyaw-rz);na=True;lt=time.time();st='N';cc=l;s_t=0;s_ang=0;s_rot_t=0.0;s_retry=0;wrong_cnt=0;nav_cnt=0
                                        print(f"\n>> NAV {CN[l]} base_link({gx:.2f},{gy:.2f}) map({mx:.2f},{my:.2f}) car=({cx:.2f},{cy:.2f})")
                                    except:
                                        returning=False;snd_map(gx,gy);na=True;lt=time.time();st='N';cc=l;s_ang=0;s_rot_t=0.0;s_retry=0;wrong_cnt=0;nav_cnt=0
                                        print(f"\n>> NAV {CN[l]} base_link({gx:.2f},{gy:.2f})")

            else:
                nav_cnt=0  # 丢框清零
            if st in('S','N')and not na:tw.angular.z=SEARCH_W*(1 if s_retry==0 else -1)  # 旋转搜索(s_retry控向)
            if st=='S':
                if s_rot_t<=0.0:s_rot_t=time.time()
                fp_age=time.time()-fp_ts if fp_ok else 999.0
                if fp_ok and fp_age<0.5:
                    dy=car_yaw_r-s_last_yaw
                    if dy>math.pi:dy-=2*math.pi
                    elif dy<-math.pi:dy+=2*math.pi
                    if abs(dy)<1.0:s_ang+=abs(dy)
                    s_last_yaw=car_yaw_r
                else:
                    s_ang=SEARCH_W*(time.time()-s_rot_t)  # 无footprint时才按时间兜底
                    if fp_ok and fc%15==0:
                        print(f"\n[S] footprint超时 {fp_age:.1f}s，按时间兜底",end="")
                if s_ang>=6.1:  # 按实际车体yaw累计一圈，不再回同点反转
                    s_elapsed=time.time()-s_rot_t
                    s_rot_t=0.0;s_ang=0;wrong_cnt=0;nav_cnt=0;sf_t=0;s_retry=0;ck_wrong=0
                    if fallback_active:
                        if not advance_large_fallback(f"兜底点搜索一圈无果({s_elapsed:.1f}s)"):
                            fallback_active=False;d_reason='SEARCH_EXHAUSTED';st='D'
                            print(f"\n[FALLBACK] {CN.get(TARGET,'目标')}扩展搜索全部无果")
                    elif returning:
                        if return_idx+1<len(return_route):
                            return_idx+=1;nav_i=return_route[return_idx]
                            send_return_goal(nav_i);st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                            print(f"\n[R] 导航点{return_route[return_idx-1]}搜索一圈无果({s_elapsed:.1f}s)→导航点{nav_i} yaw=180°")
                        else:
                            if not start_large_fallback(f"回程导航点{return_route[-1]}搜索全部无果"):
                                if not start_large_fallback(f"回程 CHECK 扫圈全部无果"):
                                    returning=False;d_reason='SEARCH_EXHAUSTED';st='D'
                                print(f"\n[R] 回程搜索完毕，第二目标未找到")
                    else:
                        nav_i+=1
                    if not fallback_active and not returning and st!='D' and nav_i<len(NAV_PTS):
                        snd_map(*NAV_PTS[nav_i]);st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                        print(f"\n>> S一圈无果({s_elapsed:.1f}s)→下个导航点{nav_i} {NAV_PTS[nav_i]}")
                    elif not fallback_active and not returning and st!='D':
                        if not start_large_fallback(f"第一轮导航点{NAV_PTS[-1]}搜索全部无果"):
                            d_reason='SEARCH_EXHAUSTED';st='D';print(f"\n>> 所有导航点遍历完毕")

        # 停车检测——到达后CHECK居中
        if st in('N','W') and (ds>0 or go_nav or st=='W'):
            if st=='W':
                w_elapsed=time.time()-lt_s
                w_done=False
                pose=current_map_pose()
                if pose is not None:
                    px,py,_,psrc,pose_age=pose
                    w_dist=math.sqrt((px-tgt_mx)**2+(py-tgt_my)**2)
                    if w_elapsed>=W_TARGET_MIN_WAIT_S and w_dist<=W_TARGET_REACHED_M:
                        w_done=True
                        print(f"\n[W] 715到达 dist={w_dist:.2f}m src={psrc} age={pose_age:.1f}s -> CHECK")
                    elif w_elapsed>=W_TARGET_MAX_WAIT_S:
                        w_done=True
                        print(f"\n[W] 715等待超时 dist={w_dist:.2f}m src={psrc} age={pose_age:.1f}s -> CHECK兜底")
                    elif fc%30==0:
                        print(f"\n[W] 等待715 dist={w_dist:.2f}/{W_TARGET_REACHED_M:.2f}m src={psrc} t={w_elapsed:.1f}s")
                elif w_elapsed>=W_TARGET_MAX_WAIT_S:
                    w_done=True
                    print(f"\n[W] 715无定位等待超时 -> CHECK兜底")
                elif fc%30==0:
                    print(f"\n[W] 等待AMCL/odom定位进入CHECK fp_frame={fp_frame!r} t={w_elapsed:.1f}s")
                if not w_done:
                    k=_ui_tick(disp,st)
                    if k==ord('q'):break
                    continue
                lds=ds;lt_s=time.time()-3.1
            if go_nav or abs(ds-lds)<0.20:
                if time.time()-lt_s>3.0:
                    if go_nav:  # 去导航点→验证真到了再进S
                        if pre_nav_active:
                            goal_i=-1
                            tgt=PRE_NAV_PT
                            goal_name='预导航点'
                        else:
                            goal_i=return_route[return_idx] if returning else nav_i
                            tgt=(NAV_PTS[goal_i][0],NAV_PTS[goal_i][1],math.pi) if returning else NAV_PTS[nav_i]
                            goal_name=f"导航点{goal_i}{' 回程' if returning else ''}"
                        pose=current_map_pose()
                        if pose is None:
                            if fc%30==0:print(f"\n[MOVE] 等待AMCL/odom定位，暂不判定导航点到达 fp_frame={fp_frame!r}")
                            continue
                        px,py,_,psrc,pose_age=pose
                        dist=math.sqrt((px-tgt[0])**2+(py-tgt[1])**2)
                        nav_elapsed=time.time()-lt_s
                        if dist>0.3 and nav_elapsed<20.0:
                            if fc%30==0:print(f"\n[MOVE] 前往{goal_name} st=N err={dist:.2f}/0.30 src={psrc} car=({px:.2f},{py:.2f}) amcl_age={pose_age:.1f}s t={nav_elapsed:.1f}s")
                            continue
                        if dist>0.3 and nav_retry<3:  # 导航超时未到→后退脱困重发
                            nav_retry+=1
                            try:cancel_mb();clr()
                            except:pass
                            _stop_rot()
                            t=Twist();t.linear.x=-0.075
                            rt=rospy.Rate(20);end_t=time.time()+0.6
                            while time.time()<end_t and not rospy.is_shutdown():
                                pub.publish(t);rt.sleep()
                            pub.publish(Twist())
                            snd_map(*tgt);lt_s=time.time()
                            print(f"\n[N] {goal_name}未到 d={dist:.1f}m src={psrc} 重试{nav_retry}/3→后退重发")
                            continue
                        if dist>0.3:
                            if fallback_active:
                                if advance_large_fallback(f"兜底导航点未到 d={dist:.1f}m"):
                                    continue
                                fallback_active=False;d_reason='NAV_FAILED';st='D'
                                print(f"\n[FALLBACK] 兜底导航点全部未到，结束")
                                continue
                            if pre_nav_active:
                                pre_nav_active=False;nav_retry=0
                                snd_map(*NAV_PTS[0]);lt_s=time.time();lds=0;last_rem=99
                                print(f"\n[N] 预导航点多次未到 d={dist:.1f}m src={psrc}→继续前往导航点0 {fmt_nav_pt(NAV_PTS[0])}")
                                continue
                            if returning:
                                d_reason='RETURN_FAILED';st='D';print(f"\n[N] 回程导航点{goal_i}多次未到 d={dist:.1f}m，停止进入第二目标")
                                continue
                            nav_retry=0;ck_wrong=0;nav_i+=1
                            if nav_i<len(NAV_PTS):
                                snd_map(*NAV_PTS[nav_i]);lt_s=time.time();lds=0;last_rem=99
                                print(f"\n[N] 导航点{nav_i-1} 多次未到 d={dist:.1f}m src={psrc}→下个导航点{nav_i} {NAV_PTS[nav_i]}")
                            else:
                                d_reason='NAV_FAILED';st='D';print(f"\n[N] 所有导航点均未真正到达，结束")
                            continue
                        else:
                            nav_retry=0
                        if pre_nav_active:
                            try:cancel_mb()
                            except:pass
                            pre_nav_active=False;nav_retry=0
                            _stop_rot();pub.publish(Twist())
                            print(f"\n[N] 到达预导航点 {fmt_nav_pt(PRE_NAV_PT)} → AMCL按当前位姿初始化")
                            publish_current_initial_pose('after-production-entry-prenav-current',0.2)
                            try:clr()
                            except Exception as e:print(f"\n[N][WARN] 入口AMCL初始化后清costmap失败: {e}")
                            rospy.sleep(1.5)
                            snd_map(*NAV_PTS[0]);lt_s=time.time();lds=0;last_rem=99
                            print(f"\n[N] 入口AMCL初始化完成 → 前往导航点0 {fmt_nav_pt(NAV_PTS[0])}")
                            continue
                        if returning:
                            try:cancel_mb()
                            except:pass
                            nav_i=goal_i;st='S';na=False;go_nav=False;s_t=time.time();s_rot_t=time.time();s_last_yaw=car_yaw_r;s_ang=0;s_retry=0;ck_t=time.time()
                            s_too_close=False
                            print(f"\n[R] 到达导航点{goal_i}→开始旋转搜索目标二")
                            continue
                        st='S';na=False;go_nav=False;s_t=time.time();s_rot_t=time.time();s_last_yaw=car_yaw_r;s_ang=0;lt=time.time()
                        s_too_close=False
                        fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=0.30,plane=0.55)
                        if fw:s_too_close=True
                        try:cancel_mb();clr()
                        except:pass
                        print(f"\n>> 到达导航点{nav_i} {NAV_PTS[nav_i]}{' 需后退' if s_too_close else ''}{'(假到达兜底)' if dist>0.3 else ''}")
                    else:
                        # 只在车头前方像连续墙/厂牌平面时后退；锥桶点状障碍不触发
                        fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=CHECK_BACK_NEAR_M,plane=0.85)
                        ck_too_close=fw
                        st='C';na=False;rn=0;ck_t=time.time();ck_ct=0;ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0;ck_c4_wall_f=0.0;ck_c4_pre_shift_s=0.0;ck_c4_fine_force_s=0.0;ck_c4_fine_dir=1;ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0;ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None;ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0;ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None;ck_c4_recover_target_offset=0.0;ck_c4_recover_sweep_cnt=0;ck_c4_recover_sweep_s=0.0;ck_step=0;ck_ang=0;ck_last_yaw=car_yaw_r;ck_seen_target=False;ck_wrong_label=None;ck_dir=(1 if s_retry==0 else -1);ck_lost_t=0;ck_back_t=0.0;ck_lat_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0
                        print(f"\n>> CHECK[第{ck_pass+1}轮] car=({car_x:.2f},{car_y:.2f}) yaw={math.degrees(car_yaw_r):.0f}deg rz={math.degrees(rz):.0f}deg ds={ds:.2f}m front={fw_dm:.2f}m{' 需后退' if ck_too_close else ''}" + (f' 715=({tgt_mx:.2f},{tgt_my:.2f})' if ck_pass else ''))
                        try:cancel_mb()
                        except:pass
                        try:clr()
                        except:pass
            else:lds=ds;lt_s=time.time()

        # ── CHECK：原地旋转把厂牌放到视觉中央 ──
        if st=='C':
            if ck_t==0:ck_t=time.time()  # 首帧保护
            if not ck_c4:
                target_near=(bst is not None and (TARGET is None or bst['l']==TARGET) and ds>0 and ds<BACK_CLEAR_M)
                if target_near:
                    ck_too_close=True;ck_back_t=max(ck_back_t,time.time()+CHECK_BACK_HOLD_S)
                # 太近→先后退拉开距离，保证YOLO能识别；C4阶段由C4自己的距离控制接管
                if ck_too_close:
                    fw,dm,fw_cnt,fw_span=front_wall_near(scan,near=CHECK_BACK_NEAR_M,plane=0.85)
                    if fw:ck_back_t=max(ck_back_t,time.time()+CHECK_BACK_HOLD_S)

                    # 看到目标且ds<0.6，或正前方是连续墙/厂牌平面，才后退；锥桶点状障碍不触发
                    if target_near or fw or time.time()<ck_back_t:
                        reason='target' if target_near else ('wall' if fw else 'hold')
                        tw.linear.x=-0.135;print(f"\r[C] 后退拉开 {reason} ds={ds:.2f}m front={dm:.2f}m span={fw_span:.2f} cnt={fw_cnt}",end="")
                        _stop_rot();pub.publish(tw)
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue

                    # 距离已经拉开后，才用原地旋转修正大角度
                    if bst and abs(rz)>0.7:
                        tw.angular.z=0.15*(1 if rz>0 else -1);print(f"\r[C] 先转正 rz={math.degrees(rz):.0f}deg",end="")
                        _set_rot(tw.angular.z)
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue

                    ck_too_close=False;ck_back_t=0.0;tw.linear.x=0;ck_t=time.time()
                    print(f"\n[C] 距离OK → 开始旋转")
            if ck_step==0 and not ck_c4:
                if bst:
                    if bst.get('d', 0.0) > 1.2:
                        print(f"\n[C] 目标{CN.get(bst['l'],'?')}过远 d={bst.get('d', 0.0):.2f}m>1.20m，按误识别继续扫圈")
                    elif TARGET is None or bst['l']==TARGET:
                        ck_seen_target=True;last_rz=rz
                        ck_step=1;ck_ct=0;ck_lost_t=0
                        _stop_rot();pub.publish(Twist())
                        print(f"\n[C] 已确认目标 {CN[bst['l']]} → 开始居中")
                    elif TARGET is not None:
                        ck_wrong_label=bst['l']
                if ck_step==1:
                    pass
                else:
                    if fp_ok:
                        dy=car_yaw_r-ck_last_yaw
                        if dy>math.pi:dy-=2*math.pi
                        elif dy<-math.pi:dy+=2*math.pi
                        if abs(dy)<1.0:ck_ang+=abs(dy)
                        ck_last_yaw=car_yaw_r
                    else:
                        ck_ang+=0.12*0.07
                    if ck_ang<6.1:
                        fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=CHECK_BACK_NEAR_M,plane=0.85)
                        if fw:
                            ck_too_close=True;ck_back_t=max(ck_back_t,time.time()+CHECK_BACK_HOLD_S)
                            _set_hold_cmd(-0.135,0.0,0.0)
                            print(f"\n[C] 扫圈发现近墙/厂牌→后退 front={fw_dm:.2f}m span={fw_span:.2f} cnt={fw_cnt}")
                            k=_ui_tick(disp,st)
                            if k==ord('q'):break
                            continue
                        tw.angular.z=SEARCH_W*ck_dir
                        if fc%15==0:print(f"\n[C] CHECK扫圈 {math.degrees(ck_ang):.0f}/360 目标={'Y' if ck_seen_target else 'N'} 错类={CN.get(ck_wrong_label,'无')}")
                        _set_rot(tw.angular.z)
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue
                    _stop_rot();pub.publish(Twist());ck_step=1;ck_ct=0;ck_lost_t=0
                    print(f"\n[C] CHECK扫圈完成 目标={'Y' if ck_seen_target else 'N'} 错类={CN.get(ck_wrong_label,'无')}")
                    if not ck_seen_target:
                        if ck_wrong_label is not None and ck_wrong_label not in visited:visited.add(ck_wrong_label)
                        cc=None;s_ang=0;s_retry=1;nav_cnt=0;sf_t=0;wrong_cnt=0;ck_wrong+=1
                        if ck_wrong<2:
                            st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                            if fallback_active:send_fallback_goal()
                            elif returning:send_return_goal(nav_i)
                            else:snd_map(*NAV_PTS[nav_i])
                            print(f"\n[C] 一圈未确认目标→回导航点{nav_i} 反转")
                        else:
                            ck_wrong=0;s_retry=0
                            if fallback_active:
                                if advance_large_fallback(f"兜底点连续误认两次"):
                                    continue
                                fallback_active=False;d_reason='SEARCH_EXHAUSTED';st='D'
                                print("\n[FALLBACK] 兜底点连续误认两次，扩展搜索结束")
                                continue
                            if returning:
                                if return_idx+1<len(return_route):
                                    return_idx+=1;nav_i=return_route[return_idx]
                                    st='N';na=True;go_nav=True;lt_s=time.time();lds=0;send_return_goal(nav_i)
                                    print(f"\n[C] 二次未确认目标→回程下个点{nav_i} yaw=180°")
                                else:
                                    if not start_large_fallback(f"回程 CHECK 扫圈全部无果"):
                                        returning=False;d_reason='SEARCH_EXHAUSTED';st='D'
                                        print(f"\n[R] 目标二在回程导航点均未确认")
                            else:
                                nav_i+=1
                                if nav_i<len(NAV_PTS):
                                    st='N';na=True;go_nav=True;lt_s=time.time();lds=0;snd_map(*NAV_PTS[nav_i])
                                    print(f"\n[C] 二次未确认目标→下个点{nav_i} {NAV_PTS[nav_i]}")
                                else:
                                    if not start_large_fallback(f"第一轮 CHECK 扫圈全部无果"):
                                        d_reason='SEARCH_EXHAUSTED';st='D';print(f"\n>> 所有导航点遍历完毕")
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue
            # ── C4持续模式：车头垂直厂牌→沿墙横移→靠近，线速度由30Hz线程短保活 ──
            if ck_c4 and scan and len(scan.ranges)>0:
                wall_ds=[scan.ranges[(378+o)%756]for o in range(-15,16)if np.isfinite(scan.ranges[(378+o)%756]) and 0.08<scan.ranges[(378+o)%756]<5.0]
                if wall_ds:
                    w_dm=sorted(wall_ds)[len(wall_ds)//2]
                    left_ds=[scan.ranges[(378+o)%756]for o in range(-15,-6)if np.isfinite(scan.ranges[(378+o)%756]) and 0.08<scan.ranges[(378+o)%756]<5.0]
                    right_ds=[scan.ranges[(378+o)%756]for o in range(7,16)if np.isfinite(scan.ranges[(378+o)%756]) and 0.08<scan.ranges[(378+o)%756]<5.0]
                    wl=sorted(left_ds)[len(left_ds)//2]if left_ds else w_dm
                    wr=sorted(right_ds)[len(right_ds)//2]if right_ds else w_dm
                    wall_ang=math.atan2(wl-wr,0.3)  # LiDAR fallback: front local plane angle.
                    rz_hint=rz if bst is not None else last_rz
                    vision_bias=c4_visual_side_bias(bst)
                    fixed_wall=fixed_wall_error(rz_hint,vision_bias)
                    if ck_c4_wall_lock_banned:
                        fixed_wall=None
                    wall_src='lidar'
                    wall_name='?'
                    wall_pose_age=999.0
                    wall_face_yaw=0.0
                    wall_lat_dir=ck_c4_wall_lat_dir
                    sign_x=sign_y=None
                    raw_delta=0.0
                    wall_locked=False
                    if fixed_wall is not None:
                        wall_err,candidate_name,candidate_face,wall_x,wall_y,wall_pose_src,wall_pose_age,wall_mode,wall_hit_t=fixed_wall
                        pose_for_wall=current_map_pose()
                        if not ck_c4_wall_locked:
                            if wall_mode=='ray':
                                ck_c4_wall_name=candidate_name
                                ck_c4_wall_face=candidate_face
                                ck_c4_wall_locked=True
                                ck_c4_wall_last=wall_err
                                ck_c4_wall_jump_cnt=0
                                print(f"\n[C4] lock_wall name={ck_c4_wall_name} face={math.degrees(ck_c4_wall_face):.0f}deg src=ray vb={vision_bias}")
                            elif pose_for_wall is not None:
                                px0,py0,pyaw0,_,_=pose_for_wall
                                nearest=nearest_fixed_wall(px0,py0)
                                ck_c4_wall_name=nearest[1]
                                ck_c4_wall_face=nearest[2]
                                ck_c4_wall_locked=True
                                ck_c4_wall_last=norm_ang(ck_c4_wall_face-pyaw0)
                                ck_c4_wall_jump_cnt=0
                                print(f"\n[C4] lock_wall name={ck_c4_wall_name} face={math.degrees(ck_c4_wall_face):.0f}deg dist={nearest[0]:.2f}m src=nearest_pose vb={vision_bias}")
                            else:
                                if candidate_name==ck_c4_wall_name:
                                    ck_c4_wall_jump_cnt+=1
                                else:
                                    ck_c4_wall_name=candidate_name
                                    ck_c4_wall_face=candidate_face
                                    ck_c4_wall_jump_cnt=1
                                if ck_c4_wall_jump_cnt>=2:
                                    ck_c4_wall_locked=True
                                    ck_c4_wall_face=candidate_face
                                    ck_c4_wall_last=wall_err
                                    ck_c4_wall_jump_cnt=0
                                    print(f"\n[C4] lock_wall name={ck_c4_wall_name} face={math.degrees(ck_c4_wall_face):.0f}deg src=candidate vb={vision_bias}")
                        if ck_c4_wall_locked:
                            wall_locked=True
                            wall_name=ck_c4_wall_name
                            wall_face_yaw=ck_c4_wall_face
                            if pose_for_wall is not None:
                                px,py,pyaw,_,_=pose_for_wall
                                locked_err=norm_ang(wall_face_yaw-pyaw)
                            else:
                                locked_err=ck_c4_wall_last
                            raw_delta=norm_ang(wall_ang-locked_err)
                            reject_locked_wall=(abs(raw_delta)>C4_WALL_LOCK_REJECT_DELTA and
                                                abs(wall_ang)<=C4_WALL_LOCK_REJECT_RAW)
                            if reject_locked_wall:
                                print(f"\n[C4] locked_wall_reject raw={math.degrees(wall_ang):.0f}deg "
                                      f"locked={math.degrees(locked_err):.0f}deg "
                                      f"delta={math.degrees(raw_delta):.0f}deg "
                                      f"name={wall_name} -> lidar ban=1")
                                ck_c4_wall_locked=False
                                ck_c4_wall_lock_banned=True
                                ck_c4_wall_name=''
                                ck_c4_wall_face=0.0
                                ck_c4_wall_lat_dir=0
                                ck_c4_wall_jump_cnt=0
                                ck_c4_wall_last=wall_ang
                                ck_c4_wall_f=wall_ang
                                wall_used=wall_ang
                                wall_src='lidar/corner-reject'
                                wall_name='?'
                                wall_face_yaw=0.0
                                wall_lat_dir=0
                                ck_c4_raw_only=False
                            else:
                                if abs(raw_delta)>C4_WALL_LOCK_JUMP:
                                    ck_c4_wall_jump_cnt+=1
                                    if fc%15==0:
                                        print(f"\n[C4] raw_wall_jump raw={math.degrees(wall_ang):.0f}deg locked={math.degrees(locked_err):.0f}deg ignore={math.degrees(raw_delta):.0f}deg")
                                else:
                                    ck_c4_wall_jump_cnt=0
                                if abs(ck_c4_wall_last)<1e-6:
                                    ck_c4_wall_last=locked_err
                                else:
                                    step_err=norm_ang(locked_err-ck_c4_wall_last)
                                    ck_c4_wall_last=norm_ang(ck_c4_wall_last+C4_WALL_FILTER_ALPHA*step_err)
                                ck_c4_wall_f=ck_c4_wall_last
                                wall_used=ck_c4_wall_f
                                wall_src=f'locked/{wall_name}'
                                ck_c4_raw_only=False
                                if pose_for_wall is not None and bst is not None and ds>0 and ck_c4_wall_lat_dir==0:
                                    px,py,pyaw,_,_=pose_for_wall
                                    hit=fixed_wall_ray_hit(px,py,pyaw,wall_name,rz_hint)
                                    if hit is not None:
                                        sign_x,sign_y,_=hit
                                    else:
                                        sign_x=px+ds*math.cos(pyaw-rz_hint)
                                        sign_y=py+ds*math.sin(pyaw-rz_hint)
                                    lat_guess=fixed_wall_lateral_dir(px,py,pyaw,wall_name,sign_x,sign_y)
                                    if lat_guess!=0:
                                        ck_c4_wall_lat_dir=lat_guess
                                wall_lat_dir=ck_c4_wall_lat_dir
                        else:
                            wall_name=candidate_name
                            wall_face_yaw=candidate_face
                            wall_used=wall_err
                            ck_c4_wall_f=wall_err
                            wall_src=f'candidate/{wall_name}'
                            ck_c4_raw_only=False
                    elif ck_c4_wall_locked:
                        pose_for_wall=current_map_pose()
                        if pose_for_wall is not None:
                            px,py,pyaw,_,_=pose_for_wall
                            wall_name=ck_c4_wall_name
                            wall_face_yaw=ck_c4_wall_face
                            locked_err=norm_ang(wall_face_yaw-pyaw)
                            raw_delta=norm_ang(wall_ang-locked_err)
                            reject_locked_wall=(abs(raw_delta)>C4_WALL_LOCK_REJECT_DELTA and
                                                abs(wall_ang)<=C4_WALL_LOCK_REJECT_RAW)
                            if reject_locked_wall:
                                print(f"\n[C4] locked_wall_reject raw={math.degrees(wall_ang):.0f}deg "
                                      f"locked={math.degrees(locked_err):.0f}deg "
                                      f"delta={math.degrees(raw_delta):.0f}deg "
                                      f"name={wall_name} -> lidar ban=1")
                                ck_c4_wall_locked=False
                                ck_c4_wall_lock_banned=True
                                ck_c4_wall_name=''
                                ck_c4_wall_face=0.0
                                ck_c4_wall_lat_dir=0
                                ck_c4_wall_jump_cnt=0
                                ck_c4_wall_last=wall_ang
                                wall_used=wall_ang
                                ck_c4_wall_f=wall_used
                                wall_src='lidar/corner-reject'
                                wall_name='?'
                                wall_face_yaw=0.0
                                wall_lat_dir=0
                                ck_c4_raw_only=False
                            else:
                                if abs(ck_c4_wall_last)<1e-6:
                                    ck_c4_wall_last=locked_err
                                else:
                                    step_err=norm_ang(locked_err-ck_c4_wall_last)
                                    ck_c4_wall_last=norm_ang(ck_c4_wall_last+C4_WALL_FILTER_ALPHA*step_err)
                                wall_used=ck_c4_wall_last
                                ck_c4_wall_f=wall_used
                                wall_src=f'locked/{wall_name}/pose'
                                ck_c4_raw_only=False
                        else:
                            wall_used=ck_c4_wall_last
                            ck_c4_wall_f=wall_used
                            wall_src=f'locked/{ck_c4_wall_name}/last'
                            ck_c4_raw_only=False
                    else:
                        if abs(ck_c4_wall_last)<1e-6:
                            ck_c4_wall_last=wall_ang
                        raw_delta=norm_ang(wall_ang-ck_c4_wall_last)
                        if abs(raw_delta)>C4_WALL_LOCK_JUMP:
                            ck_c4_wall_jump_cnt+=1
                            if fc%15==0:
                                print(f"\n[C4] raw_wall_jump raw={math.degrees(wall_ang):.0f}deg last={math.degrees(ck_c4_wall_last):.0f}deg ignore={math.degrees(raw_delta):.0f}deg")
                        else:
                            ck_c4_wall_jump_cnt=0
                            ck_c4_wall_last=norm_ang(ck_c4_wall_last+C4_WALL_FILTER_ALPHA*raw_delta)
                        wall_used=ck_c4_wall_last
                        ck_c4_wall_f=wall_used
                        wall_src='lidar/filtered'
                        ck_c4_raw_only=False
                    now=time.time()
                    c4_fw,c4_front,c4_cnt,c4_span=front_wall_near(scan,near=C4_WORK_MIN,plane=0.85)
                    target_visible=(bst is not None and (TARGET is None or bst['l']==TARGET))
                    c4_target_emergency=(target_visible and ds>0 and ds<C4_EMERGENCY_NEAR_M and abs(rz)<math.radians(8.0))
                    wall_lat_ok=c4_wall_lat_reliable(wall_src,wall_lat_dir)
                    if target_visible:
                        ck_c4_seen_t=now;ck_c4_last_rz=rz
                    lost_age=(now-ck_c4_seen_t) if ck_c4_seen_t>0.0 else 999.0
                    c4_recovery_stage=ck_c4_stage in (0,1,2,8)
                    if c4_recovery_stage and (c4_fw or c4_target_emergency):
                        tw.linear.x=-0.16
                        _set_hold_cmd(tw.linear.x,tw.linear.y,tw.angular.z)
                        why='target_emergency' if c4_target_emergency else 'wall'
                        print(f"\n[C4] 太近→后退 {why} front={c4_front:.2f}m ds={ds:.2f}m rz={math.degrees(rz):.1f}deg wall={math.degrees(wall_used):.0f}deg raw={math.degrees(wall_ang):.0f}deg src={wall_src} span={c4_span:.2f} cnt={c4_cnt}")
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue
                    if ck_c4_stage==0:
                        if ck_c4_center_backoff_t>0.0:
                            if now<ck_c4_center_backoff_t:
                                tw=Twist();tw.linear.x=-C4_CENTER_BACKOFF_SPEED
                                ck_c4_hold_t=0.0
                                if fc%15==0:
                                    print(f"\n[C4] visual_center backoff x={tw.linear.x:.2f} remain={ck_c4_center_backoff_t-now:.1f}s")
                            else:
                                ck_c4_center_backoff_t=0.0
                                ck_c4_stage=1;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_c4_wall_f=wall_used
                                tw=Twist()
                                if fc%15==0:
                                    print(f"\n[C4] visual_center backoff done -> coarse relock wall={math.degrees(wall_used):.0f}deg")
                        elif w_dm>C4_WORK_MAX:
                            tw.linear.x=0.18;ck_c4_hold_t=0.0
                            if fc%15==0:print(f"\n[C4] loop_distance 靠近到50cm front={w_dm:.2f}m")
                        elif w_dm<C4_WORK_MIN:
                            tw.linear.x=-0.16;ck_c4_hold_t=0.0
                            if fc%15==0:print(f"\n[C4] loop_distance 太近→回50cm front={w_dm:.2f}m")
                        else:
                            if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                            if now-ck_c4_hold_t>0.4:
                                ck_c4_stage=1;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_c4_wall_f=wall_used
                                print(f"\n[C4] 工作距离OK front={w_dm:.2f}m→开始垂直墙面 src={wall_src} face={math.degrees(wall_face_yaw):.0f}deg age={wall_pose_age:.1f}s")
                    elif ck_c4_stage==1:
                        wall_elapsed=now-ck_c4_stage_t
                        coarse_timeout_accept=(wall_elapsed>=C4_WALL_FORCE_TIMEOUT and abs(wall_used)<=C4_WALL_COARSE_TIMEOUT_ACCEPT)
                        if abs(wall_used)>C4_WALL_COARSE and not coarse_timeout_accept:
                            rot_speed=C4_WALL_ROT_SPEED if wall_elapsed<C4_WALL_ALIGN_TIMEOUT else C4_WALL_FORCE_ROT_SPEED
                            turn_sign,_=_c4_wall_turn_sign(wall_used,now,1,allow_flip=not ck_c4_raw_only)
                            tw.angular.z=rot_speed*turn_sign
                            ck_c4_hold_t=0.0
                            if fc%15==0:
                                tag='coarse_align' if wall_elapsed<C4_WALL_ALIGN_TIMEOUT else 'coarse_keep'
                                print(f"\n[C4] {tag} wall={math.degrees(wall_used):.0f}deg raw={math.degrees(wall_ang):.0f}deg need<={math.degrees(C4_WALL_COARSE):.0f}deg src={wall_src} face={math.degrees(wall_face_yaw):.0f}deg az={tw.angular.z:.2f} mul={ck_c4_rot_mul} t={wall_elapsed:.1f}s")
                                if not target_visible and lost_age>C4_VERTICAL_LOST_GRACE_S:print(f"\n[C4] vertical_lost_continue lost={lost_age:.1f}s wall={math.degrees(wall_used):.0f}deg")
                        else:
                            if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                            if now-ck_c4_hold_t>0.25:
                                if not target_visible:
                                    ck_c4_stage=8;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                    ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                    ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,0)
                                    print(f"\n[C4] coarse_done but lost target -> recover_box wall={math.degrees(wall_used):.0f}deg lost={lost_age:.1f}s dir={ck_lat_dir}/{lat_src}")
                                    k=_ui_tick(disp,st)
                                    if k==ord('q'):break
                                    continue
                                seed_deg=abs(math.degrees(wall_used))
                                shift_s=C4_PRE_CENTER_SHIFT_BASE_S+C4_PRE_CENTER_SHIFT_GAIN_S*max(0.0,seed_deg-C4_PRE_CENTER_SHIFT_REF_DEG)
                                if not wall_lat_ok:
                                    ck_c4_pre_shift_s=0.0
                                else:
                                    ck_c4_pre_shift_s=min(C4_PRE_CENTER_SHIFT_MAX_S,max(C4_PRE_CENTER_SHIFT_BASE_S,shift_s))
                                fine_delta_rad=max(0.0,math.radians(seed_deg)-C4_WALL_FINE)
                                fine_s=C4_FINE_FORCE_BASE_S+(fine_delta_rad/C4_FINE_ROT_SPEED)*C4_FINE_FORCE_GAIN_S
                                ck_c4_fine_force_s=(min(C4_FINE_FORCE_MAX_S,fine_s)
                                                    if fine_delta_rad>0.0 and not ck_c4_raw_only else 0.0)
                                ck_c4_fine_dir=(1 if wall_used>0 else -1)
                                ck_c4_stage=2;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                if wall_lat_ok:
                                    ck_lat_dir,lat_src=c4_pick_lat_dir(wall_lat_dir,rz,ck_lat_dir)
                                else:
                                    ck_lat_dir,lat_src=0,'reject'
                                reason='timeout_accept' if coarse_timeout_accept else 'angle'
                                print(f"\n[C4] coarse_done({reason}) wall={seed_deg:.0f}deg "
                                      f"raw={math.degrees(wall_ang):.0f}deg src={wall_src} lat={wall_lat_dir}/{lat_src} -> {'skip_pre_shift' if not wall_lat_ok else 'pre_shift'} dir={ck_lat_dir} shift={ck_c4_pre_shift_s:.2f}s fine={ck_c4_fine_force_s:.2f}s")
                    elif ck_c4_stage==2:
                        stage2_age=now-ck_c4_stage_t
                        if stage2_age<ck_c4_pre_shift_s:
                            tw.linear.y=C4_LAT_OUTPUT_INVERT*C4_PRE_CENTER_LAT_SPEED*ck_lat_dir
                            ck_c4_hold_t=0.0
                            if fc%15==0:
                                print(f"\n[C4] 粗垂直后先小幅横移 dir={ck_lat_dir} y={tw.linear.y:.2f} wall={math.degrees(wall_used):.0f}deg t={ck_c4_pre_shift_s:.2f}s")
                        else:
                            ck_c4_stage=3;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                            if wall_lat_ok:
                                ck_lat_dir,lat_src=c4_pick_lat_dir(wall_lat_dir,rz,ck_lat_dir)
                            else:
                                ck_lat_dir,lat_src=0,'reject'
                            print(f"\n[C4] 小幅横移完成→细垂直 dir={ck_lat_dir}")
                    elif ck_c4_stage==3:
                        stage3_age=now-ck_c4_stage_t
                        if stage3_age<ck_c4_fine_force_s:
                            fine_sign,_=_c4_wall_turn_sign(wall_used,now,3,allow_flip=not ck_c4_raw_only)
                            tw.angular.z=C4_FINE_ROT_SPEED*fine_sign
                            ck_lat_dir,lat_src=c4_pick_lat_dir(wall_lat_dir,rz,ck_lat_dir)
                            tw.linear.y=0.0
                            ck_c4_hold_t=0.0
                            if fc%15==0:
                                print(f"\n[C4] fine_force(line) wall={math.degrees(wall_used):.0f}deg raw={math.degrees(wall_ang):.0f}deg az={tw.angular.z:.2f} y={tw.linear.y:.2f} dir={ck_lat_dir}/{lat_src} mul={ck_c4_rot_mul}")
                        elif stage3_age>=C4_WALL_FINE_TIMEOUT and abs(wall_used)>C4_WALL_FINE:
                            fine_sign,fine_diverging=_c4_wall_turn_sign(
                                wall_used,now,3,allow_flip=not ck_c4_raw_only)
                            if fine_diverging and abs(wall_used)<=C4_VISUAL_VISIBLE_REVERT_WALL:
                                tw.angular.z=C4_FINE_MIN_ROT_SPEED*fine_sign
                                tw.linear.y=0.0
                                ck_c4_hold_t=0.0
                                if fc%15==0:
                                    print(f"\n[C4] fine发散→继续垂直 wall={math.degrees(wall_used):.0f}deg "
                                          f"raw={math.degrees(wall_ang):.0f}deg az={tw.angular.z:.2f} "
                                          f"mul={ck_c4_rot_mul}")
                                _set_rot(tw.angular.z)
                                k=_ui_tick(disp,st)
                                if k==ord('q'):break
                                continue
                            if abs(wall_used)>C4_VISUAL_VISIBLE_REVERT_WALL:
                                ck_c4_stage=1;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0
                                ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                print(f"\n[C4] fine角度过大→回粗垂直 wall={math.degrees(wall_used):.0f}deg "
                                      f"raw={math.degrees(wall_ang):.0f}deg")
                                _stop_rot();pub.publish(Twist())
                                k=_ui_tick(disp,st)
                                if k==ord('q'):break
                                continue
                            if target_visible and abs(wall_used)<=C4_VISUAL_VISIBLE_REVERT_WALL:
                                ck_c4_stage=4;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                if ck_c4_center_stall_t<=0.0:
                                    ck_c4_center_stall_t=now;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0
                                print(f"\n[C4] fine_timeout visible wall={math.degrees(wall_used):.0f}deg -> visual_center")
                                continue
                            pose=current_map_pose()
                            if pose is not None:
                                px,py,pyaw,psrc,pose_age=pose
                                if ck_c4_fine_shift_origin_x is None:
                                    ck_c4_fine_shift_origin_x=px
                                    ck_c4_fine_shift_origin_y=py
                                    ck_c4_fine_shift_origin_yaw=pyaw
                                    ck_c4_fine_shift_cnt=0
                                offset=c4_lateral_offset_from_origin(
                                    px,py,ck_c4_fine_shift_origin_x,
                                    ck_c4_fine_shift_origin_y,
                                    ck_c4_fine_shift_origin_yaw)
                                ck_c4_fine_shift_target_offset=c4_fine_shift_target(ck_c4_fine_shift_cnt)
                                shift_err=ck_c4_fine_shift_target_offset-offset
                                ck_c4_fine_shift_dir=(1 if shift_err>0 else -1)
                                move_m=abs(shift_err)
                                ck_c4_fine_shift_s=max(
                                    1.0,
                                    move_m/max(C4_PRE_CENTER_LAT_SPEED,1e-3)+C4_FINE_SHIFT_TIMEOUT_PAD_S)
                                ck_c4_fine_shift_cnt+=1
                                ck_c4_stage=6;ck_c4_stage_t=now;ck_c4_hold_t=0.0;tw=Twist()
                                print(f"\n[C4] fine_timeout wall={math.degrees(wall_used):.0f}deg "
                                      f"-> 原点横移到{ck_c4_fine_shift_target_offset*100:+.0f}cm "
                                      f"offset={offset:+.2f}m err={shift_err:+.2f}m "
                                      f"dir={ck_c4_fine_shift_dir} src={psrc} age={pose_age:.1f}s "
                                      f"t={ck_c4_fine_shift_s:.2f}s count={ck_c4_fine_shift_cnt}")
                            else:
                                fine_sign,_=_c4_wall_turn_sign(wall_used,now,3,allow_flip=not ck_c4_raw_only)
                                tw.angular.z=C4_FINE_MIN_ROT_SPEED*fine_sign
                                ck_c4_hold_t=0.0
                                if fc%15==0:
                                    print(f"\n[C4] fine_timeout 无定位原点→继续垂直 "
                                          f"wall={math.degrees(wall_used):.0f}deg az={tw.angular.z:.2f}")
                        elif abs(wall_used)>C4_WALL_FINE:
                            # 低速保持不能低于底盘起转阈值，否则会出现终端持续输出但车体不动。
                            rot_speed=C4_FINE_ROT_SPEED if stage3_age<C4_WALL_FINE_TIMEOUT else max(C4_FINE_MIN_ROT_SPEED,C4_FINE_ROT_SPEED*0.6)
                            fine_sign,_=_c4_wall_turn_sign(wall_used,now,3,allow_flip=not ck_c4_raw_only)
                            tw.angular.z=rot_speed*fine_sign
                            ck_lat_dir,lat_src=c4_pick_lat_dir(wall_lat_dir,rz,ck_lat_dir)
                            tw.linear.y=0.0
                            ck_c4_hold_t=0.0
                            if fc%15==0:
                                tag='fine_align(line)' if stage3_age<C4_WALL_FINE_TIMEOUT else 'fine_force(line)'
                                print(f"\n[C4] {tag} wall={math.degrees(wall_used):.0f}deg raw={math.degrees(wall_ang):.0f}deg az={tw.angular.z:.2f} y={tw.linear.y:.2f} dir={ck_lat_dir}/{lat_src} mul={ck_c4_rot_mul}")
                                if not target_visible and lost_age>C4_VERTICAL_LOST_GRACE_S:print(f"\n[C4] fine_lost_continue lost={lost_age:.1f}s wall={math.degrees(wall_used):.0f}deg")
                        else:
                            if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                            if now-ck_c4_hold_t>C4_WALL_FINE_HOLD_S and abs(wall_used)<=C4_WALL_FINE:
                                if target_visible:
                                    ck_c4_stage=4;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                    if ck_c4_center_stall_t<=0.0:
                                        ck_c4_center_stall_t=now;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0
                                    print(f"\n[C4] fine_done(line) -> visual_center")
                                else:
                                    ck_c4_stage=8;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                    ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                    ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,0)
                                    print(f"\n[C4] fine_done but lost target -> recover_box lost={lost_age:.1f}s dir={ck_lat_dir}/{lat_src}")
                        if abs(tw.linear.x)>1e-4 or abs(tw.linear.y)>1e-4:
                            _set_hold_cmd(tw.linear.x,tw.linear.y,tw.angular.z)
                        elif abs(tw.angular.z)>1e-4:
                            _set_rot(tw.angular.z)
                        else:
                            _stop_rot();pub.publish(Twist())
                        k=_ui_tick(disp,st)
                        if k==ord('q'):break
                        continue
                    elif ck_c4_stage==6:
                        stage6_age=now-ck_c4_stage_t
                        pose=current_map_pose()
                        if pose is None:
                            tw.linear.y=0.0
                            if stage6_age>=ck_c4_fine_shift_s:
                                ck_c4_stage=8;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                                print(f"\n[C4] 原点横移定位丢失超时 -> recover_box")
                                print(f"\n[C4] origin_shift pose_lost_guard -> recover_box dir={ck_lat_dir}/{lat_src}")
                            elif fc%15==0:
                                print(f"\n[C4] 原点横移等待定位 target={ck_c4_fine_shift_target_offset:+.2f}m")
                        elif (ck_c4_fine_shift_origin_x is None or
                              ck_c4_fine_shift_origin_y is None or
                              ck_c4_fine_shift_origin_yaw is None):
                            ck_c4_stage=8;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                            ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                            ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                            print(f"\n[C4] 原点横移缺少origin -> recover_box")
                            print(f"\n[C4] origin_shift missing_origin_guard -> recover_box dir={ck_lat_dir}/{lat_src}")
                        else:
                            px,py,pyaw,psrc,pose_age=pose
                            offset=c4_lateral_offset_from_origin(
                                px,py,ck_c4_fine_shift_origin_x,
                                ck_c4_fine_shift_origin_y,
                                ck_c4_fine_shift_origin_yaw)
                            shift_err=ck_c4_fine_shift_target_offset-offset
                            if abs(shift_err)<=C4_FINE_SHIFT_TOL_M or stage6_age>=ck_c4_fine_shift_s:
                                ck_c4_stage=0;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                reason='到位' if abs(shift_err)<=C4_FINE_SHIFT_TOL_M else '超时'
                                next_label='loop_distance' if abs(shift_err)<=C4_FINE_SHIFT_TOL_M else 'timeout_guard'
                                print(f"\n[C4] fine_shift {reason} target={ck_c4_fine_shift_target_offset:+.2f}m "
                                      f"offset={offset:+.2f}m err={shift_err:+.2f}m -> {next_label}")
                                if stage6_age>=ck_c4_fine_shift_s and abs(shift_err)>C4_FINE_SHIFT_TOL_M:
                                    if target_visible:
                                        ck_c4_stage=4;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                        if ck_c4_center_stall_t<=0.0:
                                            ck_c4_center_stall_t=now;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0
                                        print(f"\n[C4] fine_shift timeout_guard seen target -> visual_center")
                                    else:
                                        ck_c4_stage=8;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                        ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                        ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                                        print(f"\n[C4] fine_shift timeout_guard lost target -> recover_box dir={ck_lat_dir}/{lat_src}")
                            else:
                                cmd_dir=1 if shift_err>0 else -1
                                ck_c4_fine_shift_dir=cmd_dir
                                tw.linear.y=C4_LAT_OUTPUT_INVERT*C4_PRE_CENTER_LAT_SPEED*cmd_dir
                                if fc%15==0:
                                    print(f"\n[C4] 细垂直前原点横移 target={ck_c4_fine_shift_target_offset:+.2f}m "
                                          f"offset={offset:+.2f}m err={shift_err:+.2f}m "
                                          f"dir={cmd_dir} y={tw.linear.y:.2f} "
                                          f"t={stage6_age:.2f}/{ck_c4_fine_shift_s:.2f}s")
                    elif ck_c4_stage==8:
                        if target_visible:
                            ck_c4_stage=4;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                            if ck_c4_center_stall_t<=0.0:
                                ck_c4_center_stall_t=now;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0
                            ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                            print(f"\n[C4] recover_box seen target -> visual_center rz={math.degrees(rz):.1f}deg")
                        else:
                            recover_elapsed=now-ck_c4_stage_t
                            if recover_elapsed>=C4_RECOVER_ROTATE_S:
                                ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0
                                ck_c4_wall_f=0.0;ck_c4_raw_only=False;ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False
                                ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
                                ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_rot_mul=1
                                ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0
                                ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None
                                ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0
                                ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                ck_step=0;ck_seen_target=False;ck_wrong_label=None;ck_ct=0;ck_lost_t=0
                                ck_ang=0;ck_last_yaw=car_yaw_r;ck_lat_dir=0;tw=Twist();tw.angular.z=SEARCH_W
                                print(f"\n[C4] recover_box 超时{recover_elapsed:.1f}s -> 原地旋转重找墙面")
                            else:
                                pose=current_map_pose()
                                recover_offset=0.0
                                recover_over=False
                                if pose is not None:
                                    px,py,pyaw,psrc,pose_age=pose
                                    if ck_c4_recover_origin_x is None:
                                        ck_c4_recover_origin_x=px
                                        ck_c4_recover_origin_y=py
                                        ck_c4_recover_origin_yaw=pyaw
                                        print(f"\n[C4] recover_box origin=({px:.2f},{py:.2f}) yaw={math.degrees(pyaw):.0f}deg src={psrc} age={pose_age:.1f}s")
                                    recover_offset=c4_lateral_offset_from_origin(
                                        px,py,ck_c4_recover_origin_x,
                                        ck_c4_recover_origin_y,
                                        ck_c4_recover_origin_yaw)
                                    recover_over=abs(recover_offset)>=C4_RECOVER_MAX_M
                                if recover_over:
                                    ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0
                                    ck_c4_wall_f=0.0;ck_c4_raw_only=False;ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False
                                    ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
                                    ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_rot_mul=1
                                    ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                    ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0
                                    ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None
                                    ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0
                                    ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                                    ck_step=0;ck_seen_target=False;ck_wrong_label=None;ck_ct=0;ck_lost_t=0
                                    ck_ang=0;ck_last_yaw=car_yaw_r;ck_lat_dir=0;tw=Twist();tw.angular.z=SEARCH_W
                                    print(f"\n[C4] recover_box 横移超过{C4_RECOVER_MAX_M*100:.0f}cm仍未找到 "
                                          f"offset={recover_offset:+.2f}m -> 重新旋转找厂牌/墙面")
                                elif ck_lat_dir==0:
                                    ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                                else:
                                    lat_src='latched'
                                if (not recover_over) and ck_lat_dir!=0:
                                    tw.linear.y=C4_SCAN_SPEED*ck_lat_dir
                                    if fc%15==0:print(f"\n[C4] recover_box lost={lost_age:.1f}s wall={math.degrees(wall_used):.0f}deg offset={recover_offset:+.2f}m dir={ck_lat_dir}/{lat_src} cmd_y={tw.linear.y:.2f}")
                                elif not recover_over:
                                    tw.linear.y=0.0
                                    if fc%15==0:print(f"\n[C4] recover_box no lateral dir -> wait wall={math.degrees(wall_used):.0f}deg lost={lost_age:.1f}s")
                                if (not recover_over) and pose is None and now-ck_c4_stage_t>C4_LOST_RECOVER_SWITCH_S:
                                    ck_lat_dir=-ck_lat_dir if ck_lat_dir!=0 else 1
                                    ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                    print(f"\n[C4] recover_box 无定位超时换向 dir={ck_lat_dir}")
                    elif ck_c4_stage==4:
                        if abs(wall_used)>(C4_VISUAL_VISIBLE_REVERT_WALL if (bst and (TARGET is None or bst['l']==TARGET)) else C4_VISUAL_REVERT_WALL):
                            ck_c4_stage=3;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                            print(f"\n[C4] 视觉居中前墙角又偏了→回细垂直 wall={math.degrees(wall_used):.0f}deg")
                        elif bst and (TARGET is None or bst['l']==TARGET) and abs(rz)>C4_CENTER_RZ_DEADBAND:
                            want_dir=(-1 if rz>0 else 1)
                            if ck_center_dir==0:
                                ck_center_dir,center_src=c4_pick_center_dir(wall_lat_dir,rz,want_dir)
                            if want_dir!=ck_center_dir:
                                tw=Twist()
                                if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                                if fc%15==0:
                                    print(f"\n[C4] visual_center crossed rz={math.degrees(rz):.1f}deg hold dir={ck_center_dir}")
                                if now-ck_c4_hold_t>C4_CENTER_HOLD_S:
                                    ck_c4_stage=5;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0;tw=Twist()
                                    print(f"\n[C4] visual_center done(crossed) -> final_approach")
                            else:
                                ck_lat_dir=ck_center_dir
                                if ck_c4_center_stall_t<=0.0:
                                    ck_c4_center_stall_t=now
                                if now-ck_c4_center_stall_t>=C4_CENTER_REVERSE_TIMEOUT:
                                    if ck_c4_center_fail_cnt==0:
                                        ck_c4_center_mul*=-1
                                        ck_c4_center_fail_cnt=1
                                        ck_c4_center_stall_t=now
                                        ck_c4_stage_t=now
                                        ck_c4_hold_t=0.0
                                        if fc%15==0:
                                            print(f"\n[C4] visual_center timeout -> reverse mul={ck_c4_center_mul} dir={ck_center_dir}/{center_src}")
                                    else:
                                        ck_c4_stage=0;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                        ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=now+C4_CENTER_BACKOFF_S;ck_c4_center_stall_t=0.0
                                        ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False;ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
                                        ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_raw_only=False
                                        ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                        tw=Twist();tw.linear.x=-C4_CENTER_BACKOFF_SPEED
                                        if fc%15==0:
                                            print(f"\n[C4] visual_center timeout twice -> backoff x={tw.linear.x:.2f} then relock")
                                else:
                                    tw.linear.y=-C4_LAT_SPEED*ck_center_dir*ck_c4_center_mul
                                    ck_c4_hold_t=0.0
                                    if fc%15==0:
                                        print(f"\n[C4] visual_center rz={math.degrees(rz):.1f}deg cmd_y={tw.linear.y:.2f} dir={ck_center_dir}/{center_src} mul={ck_c4_center_mul}")
                        elif bst and (TARGET is None or bst['l']==TARGET):
                            if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                            if now-ck_c4_hold_t>C4_CENTER_HOLD_S:
                                ck_c4_stage=5;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0;tw=Twist()
                                print(f"\n[C4] 视觉居中完成→最终靠近")
                        else:
                            ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                            if ck_lat_dir!=0:
                                tw.linear.y=C4_SCAN_SPEED*ck_lat_dir
                                if fc%30==0:print(f"\n[C4] 丢框→沿墙扫 dir={ck_lat_dir}/{lat_src} lat={wall_lat_dir} cmd_y={tw.linear.y:.2f}")
                            else:
                                tw.linear.y=0.0
                                if fc%30==0:print(f"\n[C4] 丢框但无可靠横移方向→停止等框 lat={wall_lat_dir}")
                            if now-ck_c4_stage_t>6.0:
                                ck_lat_dir=-ck_lat_dir if ck_lat_dir!=0 else 1
                                ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                print(f"\n[C4] 横移超时→换向沿墙扫 dir={ck_lat_dir}")
                    elif ck_c4_stage==7:
                        center_after_fine=True
                        if abs(wall_used)>(C4_VISUAL_VISIBLE_REVERT_WALL if (bst and (TARGET is None or bst['l']==TARGET)) else C4_VISUAL_REVERT_WALL):
                            ck_c4_stage=1;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0;ck_c4_wall_f=wall_ang
                            print(f"\n[C4] visual_center wall too large -> coarse wall={math.degrees(wall_used):.0f}deg limit={math.degrees(C4_VISUAL_REVERT_WALL):.0f}deg")
                        elif bst and (TARGET is None or bst['l']==TARGET) and abs(rz)>C4_CENTER_RZ_DEADBAND:
                            want_dir=(-1 if rz>0 else 1)
                            if ck_center_dir==0:
                                ck_center_dir,center_src=c4_pick_center_dir(wall_lat_dir,rz,want_dir)
                            if want_dir!=ck_center_dir:
                                tw=Twist()
                                if fc%15==0:
                                    print(f"\n[C4] visual_center crossed rz={math.degrees(rz):.1f}deg hold dir={ck_center_dir}")
                                if now-ck_c4_hold_t>C4_CENTER_HOLD_S:
                                    ck_c4_stage=5;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0;tw=Twist()
                                    print(f"\n[C4] visual_center done(crossed) -> final_approach")
                            else:
                                lat_speed=min(C4_VISUAL_CENTER_LAT_FAST,max(C4_LAT_SPEED,0.025+0.003*abs(math.degrees(rz))))
                                if ck_c4_center_stall_t<=0.0:
                                    ck_c4_center_stall_t=now
                                if now-ck_c4_center_stall_t>=C4_CENTER_REVERSE_TIMEOUT:
                                    if ck_c4_center_fail_cnt==0:
                                        ck_c4_center_mul*=-1
                                        ck_c4_center_fail_cnt=1
                                        ck_c4_center_stall_t=now
                                        ck_c4_stage_t=now
                                        ck_c4_hold_t=0.0
                                        if fc%15==0:
                                            print(f"\n[C4] visual_center timeout -> reverse mul={ck_c4_center_mul} dir={ck_center_dir}/{center_src}")
                                    else:
                                        ck_c4_stage=0;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0
                                        ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=now+C4_CENTER_BACKOFF_S;ck_c4_center_stall_t=0.0
                                        ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False;ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
                                        ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_raw_only=False
                                        ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
                                        tw=Twist();tw.linear.x=-C4_CENTER_BACKOFF_SPEED
                                        if fc%15==0:
                                            print(f"\n[C4] visual_center timeout twice -> backoff x={tw.linear.x:.2f} then relock")
                                else:
                                    tw.linear.y=-lat_speed*ck_center_dir*ck_c4_center_mul
                                    ck_c4_hold_t=0.0
                                    if fc%15==0:
                                        print(f"\n[C4] visual_center rz={math.degrees(rz):.1f}deg cmd_y={tw.linear.y:.2f} dir={ck_center_dir}/{center_src} mul={ck_c4_center_mul}")
                        elif bst and (TARGET is None or bst['l']==TARGET):
                            if ck_c4_hold_t==0.0:ck_c4_hold_t=now
                            if now-ck_c4_hold_t>C4_CENTER_HOLD_S:
                                ck_c4_stage=5;ck_c4_stage_t=now;ck_c4_hold_t=0.0;ck_center_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0;tw=Twist()
                                print(f"\n[C4] visual_center done -> final_approach")
                        else:
                            ck_lat_dir,lat_src=c4_pick_recover_cmd_dir(wall_lat_dir,ck_c4_last_rz,ck_lat_dir)
                            if ck_lat_dir!=0:
                                tw.linear.y=C4_SCAN_SPEED*ck_lat_dir
                                if fc%30==0:print(f"\n[C4] 丢框→沿墙扫 dir={ck_lat_dir}/{lat_src} lat={wall_lat_dir} cmd_y={tw.linear.y:.2f}")
                            else:
                                tw.linear.y=0.0
                                if fc%30==0:print(f"\n[C4] 丢框但无可靠横移方向→停止等框 lat={wall_lat_dir}")
                            if now-ck_c4_stage_t>6.0:
                                ck_lat_dir=-ck_lat_dir if ck_lat_dir!=0 else 1
                                ck_c4_stage_t=now;ck_c4_hold_t=0.0
                                print(f"\n[C4] 横移超时→换向沿墙扫 dir={ck_lat_dir}")
                    else:
                        # 最终靠近阶段只沿当前姿态前进到0.40m。
                        # 垂直和居中已分段完成，此处不再回退或重新调整。
                        if abs(wall_used)>C4_WALL_FINE*1.2:
                            ck_c4_stage=3;ck_c4_stage_t=now;ck_c4_hold_t=0.0
                            print(f"\n[C4] 最终靠近前垂直又偏了→回细垂直 wall={math.degrees(wall_used):.0f}deg")
                        elif w_dm>0.4:
                            tw.linear.x=C4_FINAL_SPEED
                            if fc%15==0:
                                box_w=(bst['b'][2]-bst['b'][0]) if bst else 0
                                print(f"\n[C4] 最终靠近 d={w_dm:.2f}m w={box_w}px")
                        else:
                            d_reason='PARK_SUCCESS';st='D';tw=Twist();ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0;print(f"\n>> DONE [{CN.get(cc,'?')}]")
                else:
                    # 没有有效正前距离时不再盲目旋转，停车等待下一帧雷达数据。
                    _stop_rot();pub.publish(Twist())
                    if fc%30==0:print(f"\n[C4] 无有效正前距离→停止等待")
                if abs(tw.linear.x)>1e-4 or abs(tw.linear.y)>1e-4:
                    _set_hold_cmd(tw.linear.x,tw.linear.y,tw.angular.z)
                elif abs(tw.angular.z)>1e-4:
                    _set_rot(tw.angular.z)
                else:
                    _stop_rot();pub.publish(Twist())
                k=_ui_tick(disp,st)
                if k==ord('q'):break
                continue  # 跳过正常旋转/居中逻辑

            # 只有正确目标才居中旋转，错标全进丢框
            if bst and (TARGET is None or bst['l']==TARGET) and abs(rz)>(0.08 if ck_pass else 0.12):
                # 正确目标→居中旋转
                fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=CHECK_BACK_NEAR_M,plane=0.85)
                if fw:
                    ck_too_close=True;ck_back_t=max(ck_back_t,time.time()+CHECK_BACK_HOLD_S)
                    _set_hold_cmd(-0.135,0.0,0.0)
                    print(f"\n[C] 居中前发现近墙/厂牌→后退 front={fw_dm:.2f}m span={fw_span:.2f} cnt={fw_cnt}")
                    k=_ui_tick(disp,st)
                    if k==ord('q'):break
                    continue
                spd=0.10;tw.angular.z=spd*(1 if rz>0 else -1)
                if fc%30==0:print(f"\n[C] 旋转中 rz={math.degrees(rz):.1f}deg")
                else:print(f"\r[C] 旋转 rz={math.degrees(rz):.1f}deg",end="")
            elif bst and (TARGET is None or bst['l']==TARGET):
                tw.angular.z=0;ck_wrong_t=0  # 正确目标→开始居中
                fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=CHECK_BACK_NEAR_M,plane=0.85)
                if fw:
                    ck_too_close=True;ck_back_t=max(ck_back_t,time.time()+CHECK_BACK_HOLD_S)
                    _set_hold_cmd(-0.135,0.0,0.0)
                    print(f"\n[C] 计算前发现近墙/厂牌→后退 front={fw_dm:.2f}m span={fw_span:.2f} cnt={fw_cnt}")
                    k=_ui_tick(disp,st)
                    if k==ord('q'):break
                    continue
                if ck_ct==0:ck_ct=time.time()
                if fc%15==0:print(f"\n[C] 居中确认 {time.time()-ck_ct:.1f}s")
                if time.time()-ck_ct>1.0:
                    if cc is not None and(TARGET is None or cc==TARGET):
                        if ck_pass>=3:
                            _stop_rot();pub.publish(Twist())
                            if C4_DEBUG_WAIT_S>0:
                                print(f"\n[C4] CHECK3完成，停车等待{C4_DEBUG_WAIT_S:.0f}s，移动厂牌后自动进入C4")
                                wait_end=time.time()+C4_DEBUG_WAIT_S
                                wait_log_t=0.0
                                while time.time()<wait_end and not rospy.is_shutdown():
                                    _stop_rot();pub.publish(Twist())
                                    remain=wait_end-time.time()
                                    if time.time()-wait_log_t>0.5:
                                        wait_log_t=time.time()
                                        print(f"\r[C4] 等待移动厂牌 {max(0.0,remain):.1f}s",end="")
                                    k=_ui_tick(disp,st)
                                    if k==ord('q'):
                                        break
                                    time.sleep(0.05)
                                print("\n[C4] 等待结束→进入C4")
                                if k==ord('q'):
                                    break
                            ck_c4=True  # 触发C4持续模式
                            ck_too_close=False;ck_back_t=0.0
                            ck_c4_stage=0;ck_c4_stage_t=time.time();ck_c4_hold_t=0.0;ck_c4_wall_f=0.0
                            ck_c4_raw_only=False;ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False;ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
                            ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0
                            ck_c4_rot_mul=1;ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0;ck_c4_seen_t=time.time() if bst and (TARGET is None or bst['l']==TARGET) else 0.0;ck_c4_last_rz=rz
                            ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None;ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0
                            ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
                            ck_c4_recover_target_offset=0.0;ck_c4_recover_sweep_cnt=0;ck_c4_recover_sweep_s=0.0
                            k=_ui_tick(disp,st)
                            if k==ord('q'):break
                            continue
                        else:
                            # CHECK居中成功→715算坐标发move_base目标
                            rz_cur=rz if bst else last_rz
                            pose=current_map_pose()
                            if pose is not None:
                                calc_x,calc_y,calc_yaw,calc_src,calc_age=pose
                                try:
                                    scan_i=int((-rz_cur+math.pi)*(756/(2*math.pi))+0.5)%756
                                    ray_i,tu_dis,ray_src=pick_lidar_ray(scan,scan_i)
                                    if ray_i is not None:scan_i=ray_i
                                    else:tu_dis=ds;ray_src='ds'
                                    if np.isfinite(tu_dis)and 0.2<tu_dis<5:
                                        r1=scan.ranges[(scan_i-1)%756];r2=scan.ranges[(scan_i+1)%756]
                                        if np.isfinite(r1)and np.isfinite(r2):
                                            as_=2*math.pi/756
                                            d_x=r1*math.cos(calc_yaw-rz_cur-as_)-r2*math.cos(calc_yaw-rz_cur+as_)
                                            d_y=r1*math.sin(calc_yaw-rz_cur-as_)-r2*math.sin(calc_yaw-rz_cur+as_)
                                            if abs(d_y)>0.001 and abs(d_x)>0.001:k_zr=math.atan(-d_x/d_y)
                                            else:k_zr=calc_yaw-rz_cur
                                        else:k_zr=calc_yaw-rz_cur
                                        zr_err=abs(k_zr-calc_yaw+rz_cur)
                                        if zr_err>math.pi/2:
                                            k_zr+=math.pi
                                        k_zr=(k_zr+math.pi)%(2*math.pi)-math.pi
                                        OFF=0.52
                                        mx=calc_x+tu_dis*math.cos(calc_yaw-rz_cur)-OFF*math.cos(k_zr)
                                        my=calc_y+tu_dis*math.sin(calc_yaw-rz_cur)-OFF*math.sin(k_zr)
                                        # 钳制在生产区内(x∈[-2.05,2.55] y∈[-3.05,-1.45])
                                        mx=max(-1.90,min(2.40,mx));my=max(-2.90,min(-1.60,my))
                                        try:clr()
                                        except:pass
                                        _stop_rot();pub.publish(Twist())
                                        tgt_mx,tgt_my=mx,my
                                        snd_map(mx,my,k_zr);st='W';na=False;go_nav=False;ck_pass+=1;lt_s=time.time();lds=0
                                        print(f"\n>> 715 pose={calc_src} car=({calc_x:.2f},{calc_y:.2f}) amcl_age={calc_age:.1f}s → target=({mx:.2f},{my:.2f}) ray={scan_i}({ray_src}) kzr={math.degrees(k_zr):.1f}deg tu={tu_dis:.2f}m")
                                        k=_ui_tick(disp,st)
                                        if k==ord('q'):break
                                        continue
                                    else:_stop_rot();pub.publish(Twist());st='A';al_step=0;print("\n[C] 居中但距离无效→ALIGN")
                                    k=_ui_tick(disp,st)
                                    if k==ord('q'):break
                                    continue
                                except Exception as e:_stop_rot();pub.publish(Twist());st='A';al_step=0;print(f"\n[C] 居中但715异常({e})→ALIGN")
                                k=_ui_tick(disp,st)
                                if k==ord('q'):break
                                continue
                            else:
                                age=(time.time()-amcl_ts) if amcl_ok else 999.0
                                print(f"\r[C] 等待AMCL/odom定位 amcl_age={age:.1f}s fp={fp_frame!r}...",end="")
                                k=_ui_tick(disp,st)
                                if k==ord('q'):break
                                continue  # 等下帧，不跳ALIGN
                    else:
                        if cc is not None and (TARGET is None or cc!=TARGET):visited.add(cc)
                        cc=None;s_ang=0;s_retry=1;nav_cnt=0;sf_t=0;wrong_cnt=0;ck_wrong+=1
                    if ck_wrong<2:
                        st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                        if fallback_active:send_fallback_goal()
                        elif returning:send_return_goal(nav_i)
                        else:snd_map(*NAV_PTS[nav_i])
                        print(f"\n[C] 误认→回导航点{nav_i} 反转")
                    else:
                        ck_wrong=0;s_retry=0
                        if fallback_active:
                            if advance_large_fallback(f"兜底点连续误认两次"):
                                continue
                            fallback_active=False;d_reason='SEARCH_EXHAUSTED';st='D'
                            print("\n[FALLBACK] 兜底点连续误认两次，扩展搜索结束")
                            continue
                        if returning:
                            if return_idx+1<len(return_route):
                                return_idx+=1;nav_i=return_route[return_idx]
                                snd_map(NAV_PTS[nav_i][0],NAV_PTS[nav_i][1],math.pi);st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                                print(f"\n[C] 二次误认→回程下个点{nav_i} yaw=180°")
                            else:
                                returning=False;d_reason='SEARCH_EXHAUSTED';st='D'
                                print(f"\n[R] 目标二在回程导航点均未确认")
                        else:
                            nav_i+=1
                            if nav_i<len(NAV_PTS):
                                snd_map(*NAV_PTS[nav_i]);st='N';na=True;go_nav=True;lt_s=time.time();lds=0;print(f"\n[C] 再次误认→下个点{nav_i} {NAV_PTS[nav_i]}")
                            else:
                                if not start_large_fallback(f"第一轮 CHECK 扫圈全部无果"):
                                    d_reason='SEARCH_EXHAUSTED';st='D';print(f"\n>> 所有导航点遍历完毕")
            else:  # 丢框→旋转18s→横移20cm→再旋转
                pass  # 不重置ck_ct，掉帧恢复后继续计时
                if ck_lost_t==0:ck_lost_t=time.time()
                if time.time()-ck_lost_t>18.0 and time.time()-ck_lost_t<19.5 and scan and len(scan.ranges)>0:
                    l_side=np.nanmedian([scan.ranges[(378+o)%756]for o in range(60,120)if np.isfinite(scan.ranges[(378+o)%756])])
                    r_side=np.nanmedian([scan.ranges[(378-o)%756]for o in range(60,120)if np.isfinite(scan.ranges[(378-o)%756])])
                    if np.isfinite(l_side)and np.isfinite(r_side):
                        tw.linear.y=-0.075*(1 if l_side>r_side else -1)
                elif time.time()-ck_lost_t>=19.5:
                    ck_lost_t=0  # 横移完→重新旋转
                else:
                    tw.angular.z=SEARCH_W  # 丢框旋转与search保持一致
                t=time.time()-ck_lost_t;act='横移' if 18<t<19.5 else '旋转'
                if fc%30==0:print(f"\n[C] 丢框{act}...")
            # CHECK总超时120s→回导航点重搜
            if time.time()-ck_t>80:
                st='N';na=True;go_nav=True;lt_s=time.time();lds=0
                if fallback_active:
                    send_fallback_goal()
                    base_i,offset_step=fallback_route[fallback_idx]
                    print(f"\n[C] 兜底CHECK超时→回扩展点{base_i} "
                          f"{'X+' if offset_step==0 else 'X+Y+'}{fallback_offset_label()}")
                else:
                    snd_map(*NAV_PTS[nav_i]);print(f"\n[C] 超时→回导航点{nav_i} {NAV_PTS[nav_i]}")
            # 无超时限制→转到找到厂牌并居中为止

        # ── ALIGN：①垂直→②平移居中→③直走进框 ──
        elif st=='A':
            if scan and len(scan.ranges)>0:
                try:
                    if al_step==0:  # ① 定向+平移交替：转到rz快出视野就平移归中
                        bst_ok=bst is not None  # 只看有没有检测，不验类别
                        if fp_ok:
                            target=round(car_yaw_r/(math.pi/2))*(math.pi/2)
                            diff=target-car_yaw_r
                            if diff>math.pi:diff-=2*math.pi
                            elif diff<-math.pi:diff+=2*math.pi
                            if abs(diff)>0.04:
                                if not bst_ok:
                                    # 目标丢失→反向慢转找回
                                    tw.angular.z=-SEARCH_W*(1 if diff>0 else -1)  # 丢框旋转与search保持一致
                                    if fc%30==0:print(f"\n[A] 目标丢失 diff={math.degrees(diff):.0f}° 回找中...")
                                    else:print(f"\r[A] 回找...",end="")
                                elif abs(rz)>0.25:
                                    # 厂牌快偏出视野→暂停旋转，平移拉回中央
                                    tw.linear.y=-0.05*(1 if rz>0 else -1)
                                    if fc%30==0:print(f"\n[A] 平移归中 rz={math.degrees(rz):.0f}° diff={math.degrees(diff):.0f}°")
                                    else:print(f"\r[A] 平移归中 rz={math.degrees(rz):.0f}°",end="")
                                else:
                                    # 安全范围内→继续旋转
                                    tw.angular.z=0.08*(1 if diff>0 else -1)  # 有框慢调
                                    if fc%30==0:print(f"\n[A] 定向 diff={math.degrees(diff):.0f}° rz={math.degrees(rz):.0f}°")
                                    else:print(f"\r[A] 定向 diff={math.degrees(diff):.0f}° rz={math.degrees(rz):.0f}°",end="")
                            else:
                                al_step=1;ck_ct=0
                                print(f"\n[A] ✓ 定向完成 → 平移居中")
                        elif fc%30==0:
                            print(f"\n[A] 等待footprint...")

                    elif al_step==1:  # ② 横向平移居中（先调距离再平移）
                        fwd=[scan.ranges[(378+o)%756]for o in range(-3,4)]
                        fwd=[d for d in fwd if np.isfinite(d)and 0<d<5]
                        dm=sorted(fwd)[len(fwd)//2]if fwd else 0
                        fw,fw_dm,fw_cnt,fw_span=front_wall_near(scan,near=0.60,plane=0.85)
                        if fw:  # 只有墙/厂牌平面太近才后退，锥桶不退
                            tw.linear.x=-ALIGN_BACK_SPEED
                            ck_ct=0
                            print(f"\r[A] 后退 wall/front={fw_dm:.2f}m span={fw_span:.2f}",end="")
                        elif dm>1.5:  # 太远→前进靠近
                            tw.linear.x=0.05
                            ck_ct=0
                            print(f"\r[A] 靠近 d={dm:.2f}m",end="")
                        else:  # 距离合适(0.6~1.5m)→横向平移
                            bst_ok=bst is not None  # 只看有没有检测，不验类别
                            rz_cur=rz if bst_ok else last_rz
                            if abs(rz_cur)>0.05:
                                tw.linear.y=ALIGN_LAT_SPEED*(1 if rz_cur>0 else -1)
                                ck_ct=0
                                print(f"\r[A] 平移 rz={math.degrees(rz_cur):.1f}deg d={dm:.1f}m",end="")
                            else:
                                tw.linear.y=0
                                if ck_ct==0:ck_ct=time.time()
                                if time.time()-ck_ct>1.5:
                                    al_step=2
                                    print(f"\n[A] ✓ 平移完成 → 直走进框")

                    elif al_step==2:  # ③ 直走到停车位
                        fwd=[scan.ranges[(378+o)%756]for o in range(-3,4)]
                        fwd=[d for d in fwd if np.isfinite(d)and 0<d<5]
                        dm=sorted(fwd)[len(fwd)//2]if fwd else 0
                        if dm>0:
                            if dm>0.40:
                                tw.linear.x=0.05
                                print(f"\r[A] 靠近 d={dm:.2f}m",end="")
                            else:
                                d_reason='PARK_SUCCESS';st='D';tw=Twist()
                                print(f"\n>> DONE [{CN.get(cc,'?')}]")
                except:pass

        # 旋转线程更新：S/C只托管原地旋转；线速度和A状态由主循环直发；N/W/D完全停发
        if st in('S','C'):
            if abs(tw.linear.x)>1e-4 or abs(tw.linear.y)>1e-4:
                _stop_rot();pub.publish(tw)
            elif abs(tw.angular.z)>1e-4:
                _set_rot(tw.angular.z)
            else:
                _stop_rot()
        elif st=='A':
            _stop_rot();pub.publish(tw)
        else:
            _stop_rot()
        cv2.putText(disp,f"{st} | excl:{visited}",(10,20),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,255,0),1)
        cv2.putText(disp,"R=reset X=excl Q=quit",(10,H-30),cv2.FONT_HERSHEY_SIMPLEX,.4,(200,200,200),1)
        cv2.imshow("YN",disp)
        if fc%30==0:print(f"\r[心跳] fc={fc} st={st} cmd=({tw.linear.x:.2f},{tw.linear.y:.2f},{tw.angular.z:.2f}) rot={_rot_az:.2f} active={int(_rot_active)}",end="")
        k=cv2.waitKey(1)&0xFF
        if k==ord('q'):break
        elif k==ord('p'):
            paused=not paused
            _stop_rot();pub.publish(Twist())
            print(f"\n[{'暂停' if paused else '继续'}]")
        elif k==ord('r'):
            _stop_rot();TARGET=primary_target;task=0;nav_i=0;park_nav_i=-1;return_route=[];return_idx=0;returning=False;d_reason='';visited.clear();st='N';na=True;go_nav=True;rn=0;cc=None;lt_s=time.time();lds=0;nav_retry=0;ck_t=0;ck_ct=0;ck_too_close=False;ck_fwd=False;ck_lost_t=0;ck_wrong_t=0;s_t=0;s_retry=0;s_ang=0;s_rot_t=0.0;s_last_yaw=car_yaw_r;s_dir=1;wrong_cnt=0;ck_wrong=0;nav_cnt=0;s_too_close=False;rz=0;last_rz=0;ds=0;ck_c4=False;ck_c4_stage=0;ck_c4_stage_t=0.0;ck_c4_hold_t=0.0;ck_c4_wall_f=0.0;ck_c4_pre_shift_s=0.0;ck_c4_fine_force_s=0.0;ck_c4_fine_dir=1;ck_c4_fine_shift_cnt=0;ck_c4_fine_shift_s=0.0;ck_c4_fine_shift_dir=0;ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None;ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0;ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None;ck_c4_recover_target_offset=0.0;ck_c4_recover_sweep_cnt=0;ck_c4_recover_sweep_s=0.0;ck_step=0;ck_ang=0;ck_last_yaw=0;ck_seen_target=False;ck_wrong_label=None;ck_dir=1;ck_back_t=0.0;ck_lat_dir=0;ck_c4_center_mul=1;ck_c4_center_fail_cnt=0;ck_c4_center_backoff_t=0.0;ck_c4_center_stall_t=0.0
            fallback_active=False;fallback_route=[];fallback_idx=0
            ck_c4_raw_only=False;ck_c4_wall_locked=False;ck_c4_wall_lock_banned=False;ck_c4_wall_name='';ck_c4_wall_face=0.0;ck_c4_wall_last=0.0
            ck_c4_wall_lat_dir=0;ck_c4_wall_jump_cnt=0;ck_c4_rot_mul=1;ck_c4_eval_abs=0.0;ck_c4_eval_t=0.0;ck_c4_eval_stage=-1;ck_c4_bad_cnt=0
            ck_c4_seen_t=0.0;ck_c4_last_rz=0.0
            ck_c4_fine_shift_origin_x=None;ck_c4_fine_shift_origin_y=None;ck_c4_fine_shift_origin_yaw=None;ck_c4_fine_shift_target_offset=0.0
            ck_c4_recover_origin_x=None;ck_c4_recover_origin_y=None;ck_c4_recover_origin_yaw=None
            pre_nav_active=True;snd_map(*PRE_NAV_PT);print("\n[R] 完整重置→预导航点→目标一导航点0")
        elif k==ord('x')and bst:
            _stop_rot();visited.add(bst['l']);st='S';na=False;s_rot_t=time.time();s_last_yaw=car_yaw_r;s_ang=0;s_retry=0;print(f"\n[X] {CN[bst['l']]}")
        if st=='D':
            if d_reason=='PARK_SUCCESS':
                if task==0:
                    warehouse_name=CARGO_WAREHOUSE or reality_warehouse_name(TARGET)
                    item_name=CARGO_NAME or '[货品名称]'
                    # 子任务2语音播报占位：实体货品已停入正确仓库后必须播报。
                    voice_broadcast(
                        'SUBTASK2_PARK_SUCCESS',
                        f'已将{item_name}放入{warehouse_name}',
                        item=item_name,
                        warehouse=warehouse_name,
                        target=TARGET,
                    )
                    print("\n[INITIALPOSE] 现实停车任务播报完成 → AMCL当前位姿矫正")
                    publish_current_initial_pose('after-first-parking-voice',1.0)
                    try:clr()
                    except Exception as e:print(f"\n[INITIALPOSE][WARN] 现实停车播报后清costmap失败: {e}")
                    print(f"\n>> [{CN.get(TARGET,'any')}]停车完成,等待3s...")
                    time.sleep(3)  # 保留停车稳定等待
                else:
                    sim_warehouse_name=SIM_CARGO_WAREHOUSE or f"{CN.get(TARGET,'未知')}加工车间"
                    print(f"\n>> [{CN.get(TARGET,'any')}]第二目标停车完成，等待仿真反馈...")
                if TARGET2 is not None and task==0:
                    sim_warehouse_name=SIM_CARGO_WAREHOUSE or f"{CN.get(TARGET2,'未知')}加工车间"
                    # 子任务3准备：切换到仿真货品对应仓库，实体车先完成第二次停泊。
                    # 仿真ready/feedback不在这里发；必须等第二目标停车完成后再触发。
                    task=1;TARGET=TARGET2;visited.clear();cc=None;ck_pass=0;ck_wrong=0
                    park_nav_i=nav_i
                    # 第二目标回程搜索不能只搜一个导航点。
                    # 0/1停车后先回0，再继续覆盖1、2；2停车后从2倒序覆盖2、1、0。
                    return_route=[0,1,2] if park_nav_i<2 else [2,1,0]
                    return_idx=0;returning=True;d_reason='RETURNING'
                    nav_i=return_route[0]
                    st='N';na=True;go_nav=True;lt_s=time.time();lds=0;nav_retry=0;s_retry=0;s_ang=0;s_rot_t=0.0
                    send_return_goal(nav_i)
                    print(f"\n>> 停车点={park_nav_i}，目标二={CN[TARGET]}，开始回程搜索 {return_route}，yaw=180°")
                else:
                    if task==1:
                        sim_item_name=SIM_CARGO_NAME or '[货品名称]'
                        sim_warehouse_name=SIM_CARGO_WAREHOUSE or f"{CN.get(TARGET,'未知')}加工车间"
                        # 子任务3仿真占位：第二目标停泊完成后，发送ready并等待仿真反馈。
                        # 收到反馈后，run_subtask3_simulation内部会调用SUBTASK3_SIM_DONE语音。
                        sim_fail_reason=''
                        try:
                            sim_done = run_subtask3_simulation(
                                sim_item_name,
                                sim_warehouse_name,
                                target=TARGET,
                            )
                        except Exception as e:
                            sim_done=False
                            sim_fail_reason='仿真流程异常: {}'.format(e)
                            rospy.logerr("[SIM_HOOK] %s", sim_fail_reason)
                        if sim_done:
                            print("\n[INITIALPOSE] 仿真任务完成播报完成 → AMCL当前位姿矫正")
                            publish_current_initial_pose('after-subtask3-sim-done',1.0)
                            try:clr()
                            except Exception as e:print(f"\n[INITIALPOSE][WARN] 仿真完成播报后清costmap失败: {e}")
                            handoff_to_traffic = True
                        else:
                            handoff_to_traffic = fallback_after_sim_failure(
                                'sim-failed', sim_fail_reason)
                    else:
                        # 子任务3缺少TARGET2时无法自动执行；后续由子任务1/大模型模块写入TARGET2。
                        print("\n[SIM_HOOK] 未配置TARGET2，跳过仿真协同占位流程")
                        handoff_to_traffic = fallback_to_traffic_after_stage_failure(
                            'missing-sim-target', 'TARGET2未配置')
                    break
            elif d_reason=='SEARCH_EXHAUSTED' and task==1:
                # 仿真停车区搜索全部失败时，不再假装完成仿真任务，直接保底进入红绿灯巡线。
                handoff_to_traffic = fallback_to_traffic_after_stage_failure(
                    'sim-parking-search-exhausted',
                    '第二目标回程搜索全部失败')
                break
            else:
                if task==0 and TARGET2 is not None:
                    fail_reason=d_reason or 'UNKNOWN'
                    print(f"\n[HANDOFF][GLOBAL_FALLBACK] 现实停车阶段失败({fail_reason}) → 直接切换仿真目标搜索")
                    try:cancel_mb()
                    except:pass
                    try:clr()
                    except Exception as e:print(f"\n[INITIALPOSE][WARN] 现实失败切仿真前清costmap失败: {e}")
                    _stop_rot();pub.publish(Twist())
                    task=1;TARGET=TARGET2;visited.clear();cc=None;ck_pass=0;ck_wrong=0
                    returning=False;return_route=[];return_idx=0
                    fallback_active=False;fallback_route=[];fallback_idx=0
                    d_reason='';nav_i=0;st='N';na=True;go_nav=True
                    lt_s=time.time();lds=0;nav_retry=0;s_retry=0;s_ang=0;s_rot_t=0.0
                    wrong_cnt=0;nav_cnt=0;s_too_close=False
                    snd_map(*NAV_PTS[0])
                    print(f"\n[HANDOFF][GLOBAL_FALLBACK] 开始仿真目标 {CN.get(TARGET,'未知')} 停车区搜索 → 导航点0 {fmt_nav_pt(NAV_PTS[0])}")
                    continue
                if task==0:
                    handoff_to_traffic = fallback_to_traffic_after_stage_failure(
                        'reality-parking-failed-no-sim-target',
                        d_reason or '现实停车阶段失败且无TARGET2')
                    break
                if task==1:
                    handoff_to_traffic = fallback_to_traffic_after_stage_failure(
                        'sim-parking-failed',
                        d_reason or '仿真停车区搜索/导航失败')
                    break
                print(f"\n>> 流程结束，原因={d_reason or 'UNKNOWN'}")
                break

    _tw_stop.set();_pub_thread.join(0.5);pub.publish(Twist())  # 停车
    cap.release();cv2.destroyAllWindows()
    if handoff_to_traffic:
        prepare_traffic_handoff_via_guide()
        handoff_pose=current_map_pose()
        if handoff_pose is None:
            print("\n[HANDOFF] before-traffic-handoff no fresh pose; skip extra initialpose and enter traffic stage")
        else:
            hx,hy,hyaw,hsrc,hage=handoff_pose
            print(f"\n[HANDOFF] before-traffic pose src={hsrc} age={hage:.1f}s; skip extra initialpose")
        try:
            rospy.signal_shutdown('handoff to traffic line stage')
        except Exception:
            pass
        launch_traffic_line_stage()
    print("\n>> exit")

if __name__=='__main__':
    import argparse;p=argparse.ArgumentParser()
    p.add_argument('--target',type=int,default=None,choices=[0,1,2])
    p.add_argument('--target2',type=int,default=None,choices=[0,1,2])
    p.add_argument('--traffic-script',default='line_follower_traffic_with_avoid.py')
    p.add_argument('--traffic-debug',action='store_true')
    p.add_argument('--traffic-camera',type=int,default=0)
    p.add_argument('--traffic-goal-x',type=float,default=0.23)
    p.add_argument('--traffic-goal-y',type=float,default=-3.21)
    p.add_argument('--traffic-goal-yaw-deg',type=float,default=-90.0)
    p.add_argument('--traffic-timeout',type=float,default=120.0)
    p.add_argument('--traffic-confirm',type=int,default=2)
    p.add_argument('--traffic-rounds',type=int,default=2)
    p.add_argument('--traffic-model',default='')
    p.add_argument('--traffic-conf',type=float,default=0.50)
    p.add_argument('--traffic-advance-m',type=float,default=0.25)
    p.add_argument('--traffic-turn-deg',type=float,default=75.0)
    p.add_argument('--traffic-flip',action='store_true')
    p.add_argument('--traffic-no-flip',action='store_true')
    p.add_argument('--no-traffic-window',action='store_true')
    p.add_argument('--traffic-no-camera-profile',action='store_true')
    p.add_argument('--traffic-no-camera-restore',action='store_true')
    p.add_argument('--skip-sim',action='store_true')
    p.add_argument('--run-sim',action='store_true')
    p.add_argument('--sim-ip',default=SIM_PC_IP)
    p.add_argument('--sim-port',type=int,default=SIM_PC_PORT)
    p.add_argument('--sim-result-timeout',type=float,default=SIM_RESULT_TIMEOUT)
    p.add_argument('--sim-no-wait-result',action='store_true')
    p.add_argument('--cargo-name',default='')
    p.add_argument('--sim-cargo-name',default='')
    p.add_argument('--cargo-warehouse',default='')
    p.add_argument('--sim-cargo-warehouse',default='')
    p.add_argument('--wait-handoff-file',default=os.environ.get('YH_HANDOFF_FILE',''))
    p.add_argument('--wait-handoff-timeout',type=float,default=0.0)
    args=p.parse_args()
    if args.target is None:
        p.error('--target is required')
    if args.target2 is not None and args.target2==args.target:
        p.error('--target2 must differ from --target')
    TARGET=args.target;TARGET2=args.target2
    CARGO_NAME=args.cargo_name or os.environ.get('YH_CARGO_NAME','')
    SIM_CARGO_NAME=args.sim_cargo_name or os.environ.get('YH_SIM_CARGO_NAME','')
    CARGO_WAREHOUSE=args.cargo_warehouse or os.environ.get('YH_CARGO_WAREHOUSE','')
    SIM_CARGO_WAREHOUSE=args.sim_cargo_warehouse or os.environ.get('YH_SIM_CARGO_WAREHOUSE','')
    WAIT_HANDOFF_FILE=args.wait_handoff_file
    WAIT_HANDOFF_TIMEOUT=args.wait_handoff_timeout
    if WAIT_HANDOFF_FILE and WAIT_HANDOFF_TIMEOUT<=0 and os.path.exists(WAIT_HANDOFF_FILE):
        read_handoff_file(WAIT_HANDOFF_FILE)
    SIM_PC_IP=args.sim_ip
    SIM_PC_PORT=args.sim_port
    SIM_RESULT_TIMEOUT=args.sim_result_timeout
    SIM_WAIT_RESULT=not args.sim_no_wait_result
    SKIP_SIM=(not args.run_sim) or args.skip_sim
    TRAFFIC_SCRIPT=args.traffic_script
    print(
        f"\n[ARGS] target={TARGET}:{CN.get(TARGET)} target2={TARGET2}:{CN.get(TARGET2)} "
        f"cargo={CARGO_NAME!r} sim_cargo={SIM_CARGO_NAME!r} "
        f"handoff_file={WAIT_HANDOFF_FILE!r} wait={WAIT_HANDOFF_TIMEOUT:.1f}s "
        f"skip_sim={SKIP_SIM} sim={SIM_PC_IP}:{SIM_PC_PORT}"
    )
    TRAFFIC_ARGS=[
        '--camera',str(args.traffic_camera),
        '--goal-x',str(args.traffic_goal_x),
        '--goal-y',str(args.traffic_goal_y),
        '--goal-yaw-deg',str(args.traffic_goal_yaw_deg),
        '--traffic-timeout',str(args.traffic_timeout),
        '--traffic-confirm',str(args.traffic_confirm),
        '--traffic-rounds',str(args.traffic_rounds),
        '--traffic-conf',str(args.traffic_conf),
        '--traffic-advance-m',str(args.traffic_advance_m),
        '--traffic-turn-deg',str(args.traffic_turn_deg),
    ]
    if args.traffic_debug:
        TRAFFIC_ARGS.append('--debug')
    if args.traffic_model:
        TRAFFIC_ARGS += ['--traffic-model', args.traffic_model]
    if args.traffic_no_flip:
        TRAFFIC_ARGS.append('--no-traffic-flip')
    elif args.traffic_flip:
        TRAFFIC_ARGS.append('--traffic-flip')
    if args.no_traffic_window:
        TRAFFIC_ARGS.append('--no-traffic-window')
    if args.traffic_no_camera_profile:
        TRAFFIC_ARGS.append('--no-camera-profile')
    if args.traffic_no_camera_restore:
        TRAFFIC_ARGS.append('--no-camera-restore')
    main();sys.exit(0)
