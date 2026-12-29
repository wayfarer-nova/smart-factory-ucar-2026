# 智慧工厂 · 智能车视觉巡线（2026 讯飞创意组）

> 第 21 届全国大学生智能汽车竞赛 · 讯飞创意组「智慧工厂」赛项的实车控制代码。
>
> 赛题里最难的一段不是巡线，而是**子任务 2：看到厂牌后，把车精确停进生产区的停车位**——视觉给方向、激光给距离、里程计给增量，`move_base` 只能送到 ±10 cm，最后 30 cm 全靠自己闭环。完整拆解见 [docs/厂牌识别与停车.md](docs/厂牌识别与停车.md)。
>
> 停车和仿真协同跑完，进程再交接给**红绿灯识别选路 → 视觉巡线（左环岛 / 直行 / 右环岛）→ 锥桶避障 → 终点停车**。仓库同时收录赛道端那块 16×16 红绿灯灯板的固件（[light_flow/](light_flow/README.md)）：语音指令切灯态，和车之间只有摄像头的「眼神交流」。

**成绩**：区域选拔赛 二等奖 · 国家级 优秀奖 ｜ **比赛**：2026 年第 21 届全国大学生智能汽车竞赛 讯飞创意组

---

## 1. 这个仓库是什么

一套跑在 ROS Melodic 上的「感知 + 决策 + 底盘控制」单体节点。它把比赛任务拆成四个可以独立调试的阶段，全部由一个进程按顺序驱动：

```
AMCL 定位
  └─► move_base 导航到红绿灯前 (默认 0.25, -3.20, -90°)
        └─► 对齐朝向 → YOLOv5 识别灯色
              └─► 左转(0) / 直行(1) / 右转(2)
                    └─► 预前进 0.15 m + 预转 60°
                          └─► 巡线主循环 15 Hz
                                ├─ img_err_new9 给横向误差 ERR → PID → /cmd_vel
                                ├─ 环岛状态机（入环/环中/出环）或 直行分段状态机
                                └─ 雷达 ±10° 有障碍 → 插入「临时避障」时序
                                      └─► 视觉/雷达/距离确认 → 停车 → 语音播报
```

- **红绿灯识别**：YOLOv5（4 类：`left / red / right / straight`），imgsz=320，多轮跨灯态确认，避免单帧误判。
- **巡线**：不使用深度学习，靠 `img_err_new9`（讯飞 ucar 教学套件里的传统视觉模块）输出的横向误差做 PID，控制周期 15 Hz，速度环 30 Hz 独立线程发布。
- **避障**：锥桶/挡板进入雷达前向扇区即触发，按「停 → 横移让位 → (环岛额外转向) → 直行越过 → 横移回赛道」的定时序执行，期间关闭视觉 PID，结束后对环岛计时做补偿。
- **安全**：前向 0.40 m 强制停车、退出时连续发布零速、摄像头参数可回滚。

### 子任务 2：厂牌识别 → 定点停车（本仓库最难的一段）

不是"看到一个物体开过去"，而是在赛前量好的停车矩形里，把车摆到**离墙约 50 cm、与墙平行、正对厂牌**，横向误差厘米级。几个量必须来自不同传感器，单用一个都不够：

```
YOLOv5 厂牌（sign_pc_v4_compat.pt）→ 框底边 → 单应矩阵反投影得 rz（牌在左/中/右）
  └─► 雷达 ±30 束中位给距离 → 叠当前 AMCL 位姿旋转到 map → 得到"牌在哪、车该去哪"
        └─► 激光 ±15 束中位 w_dm（离墙多远） + 射线×停车矩形求交（墙的角度）
        └─► 715 正常：算出停车点 → move_base 送过去（±10 cm 到此为止）
              └─► C4 阶段机：纯 cmd_vel、30 Hz 闭环，走完最后 30 cm
                    ├─ 0 调到离墙 0.46–0.55 m
                    ├─ 1 粗垂直 12°
                    ├─ 2 预横移（开环，先消掉大半横向误差）
                    ├─ 3 细垂直 5°/5 cm
                    ├─ 4 视觉居中（死区 4.3°，方向交叉 + hold 0.6 s 才算居中）
                    ├─ 5 慢爬 0.12 m/s 到 0.40 m → PARK_SUCCESS
                    └─ 6/7/8 交替横移、自适应横移、丢框恢复
```

715 不可用时走 `ALIGN`（纯视觉 + 雷达三步降级）；C4 任意阶段失败则直接保底进红绿灯巡线，不阻塞整场。逐阶段条件、超时兜底、参数调法见 **[docs/厂牌识别与停车.md](docs/厂牌识别与停车.md)**。

**实测**：四个轮子全部停进停车框内、左右轮不压线，车头距厂牌板面约 5 cm。

### 国赛完整流程：两个进程接力

上面这条链是**下半程**。国赛的任务由这个总控入口串起来：它负责子任务2（生产区厂牌停车）和子任务3（仿真协同），跑完再把控制权交给巡线节点。子任务1 的二维码/大模型部分不在本仓库（见 [NOTICE](NOTICE.md)，那部分由学长实现，我们只通过交接文件消费它的结果）。

```
scripts/line_follower_nav_guo.py        总控（国赛入口）
  ├─ 上电自检：ROS 节点 / 雷达 / 定位 / 相机参数全复位
  ├─ 子任务2：导航到生产区 → 厂牌 YOLOv5 识别（sign_pc_v4_compat.pt）→ 贴墙对齐 → 定点停车
  ├─ 子任务3：TCP 通知仿真电脑跑 Gazebo 任务 → 等 RESULT → 解析货物 / 仓库
  └─ 导航到红绿灯引导点 → 左右摆头校正 AMCL 定位 → os.execv() 交接
        └─► scripts/line_follower_traffic_with_avoid.py  （红绿灯 → 巡线 → 避障 → 停车）
```

用 `os.execv` 而不是 `subprocess`，是为了让第二个进程**原地复用同一个进程镜像和相机句柄**，避免重新 `rospy.init_node`、重开 `/dev/video0` 带来的抖动与参数残留。代价是总控日志在这里断掉，排障要看两段日志。

总控代码保持了比赛现场风格（单行多语句、大量短变量名、字符串状态机），可读性一般，但它是**比赛当天真正跑的那份**，我们没有为了好看去重写它。逐段说明见 [docs/国赛流程.md](docs/国赛流程.md)。

## 2. 硬件平台

| 部件 | 说明 |
|---|---|
| 底盘 | 讯飞 ucar 麦克纳姆轮小车（可全向平移，`linear.y` 用于避障横移） |
| 主控 | 车端 x86 工控机 / 树莓派类，Ubuntu 18.04 |
| 相机 | USB 摄像头 `/dev/video0`，640×480@20fps，用 `v4l2-ctl` 写曝光/增益/对焦 |
| 雷达 | YDLIDAR（`/scan`，用于前向测距与终点停车） |
| 底盘驱动 | `ucar_controller`，订阅 `/cmd_vel`，发布 `/odom` |
| 语音 | `espeak -v zh`（任务完成播报） |

## 3. 软件环境

| 层 | 版本 |
|---|---|
| OS | Ubuntu 18.04 |
| ROS | Melodic（`move_base` + `teb_local_planner` + `global_planner` + `amcl`） |
| 定位链 | `ydlidar` → `rf2o_laser_odometry` → `robot_pose_ekf` → `amcl` |
| Python | 3.6（同时保留 Python 2 兼容写法） |
| 视觉 | OpenCV、PyTorch、YOLOv5（`torch.load` 直接读 checkpoint） |
| 厂商套件 | 讯飞 ucar 教学包：`ucar_nav`、`ucar_controller`、`meq`（**不在本仓库**，见 [NOTICE](NOTICE.md)） |

> ⚠️ 依赖里有几块**不是本仓库的代码**：`img_err_new9`（厂商传统视觉模块，接口见 [docs/img_err_new9_接口.md](docs/img_err_new9_接口.md)）、YOLOv5 源码，以及两组训练权重（`best_traffic_v5_compat.pt` 红绿灯 / `sign_pc_v4_compat.pt` 厂牌）。缺这些，节点可以起来，但巡线或识别会直接报错退出。

## 4. 目录结构

```
smart-factory-ucar-2026/
├─ scripts/
│  ├─ line_follower_nav_guo.py               国赛总控（厂牌停车 + 仿真协同 + 交接巡线）
│  ├─ car_test_client.py                     仿真电脑 TCP 客户端（START_GAZEBO---<类别>）
│  ├─ line_follower_traffic_with_avoid.py    巡线主节点（红绿灯 + 巡线 + 避障）
│  └─ traffic_light_demo.py                  脱离 ROS 的红绿灯模型验证脚本
├─ config/
│  ├─ launch/                               ucar_nav 的导航启动文件（雷达 → EKF → amcl → move_base）
│  └─ move_base_lzb/                        move_base / TEB / costmap 参数
├─ light_flow/                               赛道端红绿灯灯板（CSK5060 + 16×16 WS2812B）
│  ├─ src/                                   自写应用层：SPI 驱动、GPT 节拍状态机、点阵帧表
│  └─ patches/                               对厂商 MarsSDK 的两处改动（语音关键词 → Cmd_flag）
├─ docs/
│  ├─ 国赛流程.md                             总控的阶段划分、仿真协议、场地常量
│  ├─ 厂牌识别与停车.md                       子任务2 的完整拆解：四传感器分工、C4 阶段机、调参
│  ├─ 子任务1接口.md                          子任务1 交接 JSON 的字段契约
│  ├─ 参数说明.md                            所有可调参数的含义与调法
│  ├─ img_err_new9_接口.md                   厂商视觉模块的接口契约
│  └─ RELEASE_v1.0.0.md                      权重附件清单、校验和与已知限制
├─ requirements.txt
├─ NOTICE.md
└─ LICENSE
```

**放置位置**：`config/move_base_lzb/*.yaml` 对应 `ucar_nav/launch/config/move_base_lzb/`，`config/launch/*.launch` 放 `ucar_nav/launch/config/`，`scripts/*.py` 放 `ucar_nav/scripts/` 并 `chmod +x`。`ucar_navigation.launch` 里对 yaml 的引用路径依赖这个位置，别打乱。

## 5. 快速开始

```bash
# 1) 工作空间
cd ~/ucar4_ws/src
git clone https://github.com/wayfarer-nova/smart-factory-ucar-2026.git ucar_smart_factory
cp -r ucar_smart_factory/config/move_base_lzb/* ucar_nav/launch/config/move_base_lzb/
cp -r ucar_smart_factory/config/launch/*      ucar_nav/launch/config/
cp    ucar_smart_factory/scripts/*.py         ucar_nav/scripts/ && chmod +x ucar_nav/scripts/*.py
cd ~/ucar4_ws && catkin_make

# 2) 路径（默认值就是 /home/ucar 下的教学车布局，换机器用环境变量覆盖）
export UCAR_HOME=~/ucar                       # 下面三个都相对它推导，也可单独指定
export TRAFFIC_YOLO_ROOT=$UCAR_HOME/yolov5-v1.0
export TRAFFIC_MEQ_ROOT=$UCAR_HOME/ucar4_ws/src/meq
export TRAFFIC_WEIGHTS=$TRAFFIC_YOLO_ROOT/weights/best_traffic_v5_compat.pt

# 3) 起导航
roslaunch ucar_nav ucar_navigation.launch

# 4) 起主控（另开一个终端）
rosrun ucar_nav line_follower_traffic_with_avoid.py            # 静默
rosrun ucar_nav line_follower_traffic_with_avoid.py --debug    # 带摄像头调试窗口
```

国赛完整流程（含厂牌停车与仿真协同）从总控入口起，跑完子任务2/3 会自动 `execv` 交接给上面的巡线节点：

```bash
export SIM_PC_IP=192.168.0.50 SIM_PC_PORT=8888        # 现场仿真电脑地址
export SIGN_WEIGHTS=$TRAFFIC_YOLO_ROOT/weights/sign_pc_v4_compat.pt
rosrun ucar_nav line_follower_nav_guo.py
```

调试时也可以用键盘兜底：运行中按 `0/1/2` 直接指定左环 / 直行 / 右环，跳过红绿灯识别。常用参数：

```bash
--goal-x 0.25 --goal-y -3.20 --goal-yaw-deg -90   # 红绿灯前导航点（按你的地图改！）
--nav-timeout 120 --traffic-timeout 120
--traffic-conf 0.50 --traffic-confirm 2 --traffic-rounds 2
--traffic-advance-m 0.15 --traffic-turn-deg 60
--scan-topic /scan --no-traffic-window
--no-camera-profile / --no-camera-restore          # 不写 / 不回滚摄像头参数
```

### 单独验证红绿灯模型

不想起 ROS 全流程时，用 `scripts/traffic_light_demo.py` 只验证「权重 + 现场光照 + 箭头方向」：

```bash
export TRAFFIC_YOLO_ROOT=~/yolov5-v1.0
python scripts/traffic_light_demo.py --source 0                     # 摄像头实时
python scripts/traffic_light_demo.py --source test.jpg --save out/  # 单张图 / 目录
python scripts/traffic_light_demo.py --source 0 --geom              # 加白箭头几何校验
```

`--geom` 会把模型类别和白箭头的几何判定并排打出来。两者不一致时最值得排查：灯色对、箭头错，通常是灯面反光或检测框偏了。

### 权重文件从 Release 下载

两个 checkpoint（红绿灯 / 厂牌）不随仓库分发，在 [v1.0.0 Release](https://github.com/wayfarer-nova/smart-factory-ucar-2026/releases/tag/v1.0.0) 里：

| 文件 | 用途 | 大小 |
|---|---|---|
| `best_traffic_v5_compat.pt` | 红绿灯 4 类（`0 left` / `1 red` / `2 right` / `3 straight`） | 14.1 MB |
| `sign_pc_v4_compat.pt` | 厂牌 3 类（`0 sign_commodity` / `1 sign_electronics` / `2 sign_food`） | 14.1 MB |

校验和、加载方式与已知限制见 [docs/RELEASE_v1.0.0.md](docs/RELEASE_v1.0.0.md)。

⚠️ **类别顺序随权重版本变化**：`best_traffic_v1.pt` / `best_traffic_v3.pt` 是 `0 red` / `1 left` / `2 straight` / `3 right`，与代码里的 `TRAFFIC_CLASSES` 相反，换错权重不会报错但标签会错位。

数据集未公开（自采自标，含赛场场景）。想自己训练，按上表类别标注即可，`data.yaml` 写 `nc: 4`、`names: [left, red, right, straight]`，顺序必须和代码一致。

> 地图相关参数（导航点、终点、AMCL 初始位姿）是**针对我们那张场地地图**标定的，换场地必须重标，否则车会撞。

## 6. 关键设计（为什么这么写）

- **定位是一条有基准的坐标链，不是"看见就开"**（[文档 §2](docs/厂牌识别与停车.md)）。YOLO 框底边经 `CH_UM` 单应矩阵反投影到车体地面，得到方位角 `rz`；距离**不用**反投影结果（单目没尺度），改取雷达 `rz` 方向 ±30 束的中位；再叠加 AMCL 位姿旋转到 map，钳进生产区矩形，朝向取 `cyaw-rz`。单应矩阵、AMCL、雷达三者任一环错，后面的 C4 对齐都只是在错误基准上摆正。
- **厂牌停车是「四个传感器 + 一个阶段机」，不是视觉伺服**（[详细拆解](docs/厂牌识别与停车.md)）。停车框赛前标成 `PARK_X_*` / `PARK_Y_*` 矩形，激光射线和四条边求交算角度、正前 ±15 束中位算距离、YOLO 框反投影算左右偏、里程计算横移增量；`move_base` 只负责把车送到 ±10 cm（715 路径），之后 `ck_pass>=3` 切纯 `/cmd_vel` 的 C4 九阶段机：0 工作距离 → 1 粗垂直 12° → 2 预横移（开环）→ 3 细垂直 5°/5 cm → 4 视觉居中（死区 4.3°）→ 5 慢爬到 0.40 m，6/7/8 是交替横移、自适应横移和丢框恢复；715 不可用时用 `ALIGN` 三步降级，任意阶段失败直接保底进红绿灯。
- **墙面和锥桶用形状比例区分**。`front_wall_near` 要求 `y_span>max(0.10,0.30·d)` 且 `x_span<0.22` 才算"平面"，锥桶直径过不了这道关，所以停车逻辑不会把锥桶当墙去贴；锁定墙面后若原始雷达角与锁定角差 >25° 又落在 25° 内，判定为角点/反光并临时禁用锁定，防止对着角点做垂直。
- **仿真协同是同步阻塞的，但失败不阻塞后续任务**。发 `START_GAZEBO---<类别>` 先等 ACK，再等 RESULT（超时 780 s）；超时或仿真端异常走兜底路径继续发车，因为子任务3 失败不该拖死整场。
- **交接点复用 AMCL 而不是强制初始位姿**。子任务3 结束到红绿灯入口，到点后按**当前位姿**重发 `/initialpose`，再左右摆头（`±0.18 m/s`）让定位收敛；用固定 `-90°` 硬覆盖反而会把已经收敛的定位打散。
- **两套摄像头 profile**。红绿灯要低曝光、长焦看清远距离灯色；巡线要高增益、亮一些看清地面线。v4l2 控制是设备级状态，所以在每个阶段切换前重新写入，并在退出时恢复启动前的值，避免污染下一场比赛。
- **跨灯态多轮确认**。红灯常亮时单帧结果稳定但可能是上一条路线的残留；要求「同一方向连续 N 帧 + 至少 M 轮」才采用，`--traffic-rounds 2` 时第一轮不前进，只做确认。
- **灯板自己做，语音直接指挥**。赛道端那块红绿灯不是组委会发的道具，是我们用讯飞 CSK5060 语音套件 + 256 颗 WS2812B 点阵做的：现场说「设置为直行 / 左转 / 右转 / 红绿灯」，语音识别结果写进 `Cmd_flag`，固件按 2 s 一步走「绿箭头 → 黄 → 红」。**灯和车之间没有任何通信线**，车端完全靠 YOLOv5 看——固件见 [light_flow/](light_flow/README.md)。
- **红绿灯双层判定：YOLO + 白箭头几何**。第一层模型给 4 类；第二层对左/右箭头再裁一次检测框，HSV 取高亮低饱和的白箭头像素，按三宫格分布判断朝向——远处小目标、灯面过曝时，几何往往比模型稳。早期版本让几何覆盖模型（`TRAFFIC_GEOM_OVERRIDE=1`），最终版改成**只记录不覆盖**（日志里 `geom=log_only`），因为反光会把几何带偏；两个结果都打印，现场排「灯色对、箭头错」时一眼能看出来。
- **出环用「标志位 + 定时」而不是纯视觉**。环岛出口地面标志在高速下容易丢帧，所以 `777/666` 只作为「开始出环」的触发（且有最小帧数门槛），真正停在哪由 `*_EXIT_SECONDS` 定时直行决定 —— 这也是本仓库最需要现场重调的地方。
- **避障期间冻结环岛计时**。定时避障会额外消耗时间，若不让环岛计时暂停，出环判定会被提前触发；代码里按 `avoid_duration - LOOP_OBSTACLE_TIMER_DISCOUNT_SECONDS` 把计时器往回拨。
- **最后直行段锁方向**。末段只跟左侧单线，走到 40% 后锁死转向角，只保留极小修正，防止在终点附近被噪声带偏。

## 7. 调参

所有可调量集中在 `LineFollower` 类的类属性里，代码中已按「环岛 / 直行 / 避障 / 安全」分区并写了调大调小的方向。完整表格见 **[docs/参数说明.md](docs/参数说明.md)**。

停车相关的参数不在 `LineFollower` 里，而在 `line_follower_nav_guo.py` 顶部 44–152 行的 `C4_*` 常量区；按阶段（工作距离 / 粗垂直 / 细垂直 / 视觉居中 / 停车距离）的调法见 **[docs/厂牌识别与停车.md §8](docs/厂牌识别与停车.md)**。

## 8. 已知限制

- 视觉巡线依赖厂商模块 `img_err_new9`，**未开源**，本仓库只保留调用契约；没有它无法跑通巡线。
- 未附带训练权重与数据集（体积 + 版权原因），需要自己训练 4 类红绿灯检测器与厂牌检测器，或换成任意 YOLOv5 checkpoint 后改对应类别表。
- **总控与巡线是两个进程**，`os.execv` 之后前一段日志会断，stdout 缓冲里的最后几行可能丢失；排障建议 `stdbuf -oL` 或写文件。
- 仿真协同需要一台跑 Gazebo 的电脑，协议与目标类别是 2026 赛题专用，换赛题得改 `car_test_client.py` 与仿真端。
- 场地相关常量（`NAV_PTS`、`PARK_*`、`TRAFFIC_GUIDE_PT`、环岛计时）是单场地标定值，不具备泛化性；这是「比赛代码」而非「产品代码」。
- 未做单元测试；验证方式是实车跑完整赛道。
- 灯板固件依赖讯飞 MarsSDK（未随仓库发布），需拿官方 SDK 后打 `light_flow/patches/` 的补丁才能编译；灯板原理图 / PCB 也未收录。
- 代码在 Python 2/3 兼容写法下维护（`catkin` 环境遗留），新项目建议直接删掉兼容分支。

## 9. 许可与第三方

本项目代码以 [MIT](LICENSE) 发布。仓库内**不包含**任何厂商 SDK、YOLOv5 源码或训练权重，第三方组件清单与许可见 [NOTICE.md](NOTICE.md)。

## 10. 致谢

- 讯飞 ucar 教学套件提供了底盘、定位与 `img_err` 视觉基础
- YOLOv5（Ultralytics）提供检测框架
- `teb_local_planner` / `move_base` / `amcl` 等 ROS 社区包
- 队友与指导老师在场地、调参和通宵调试上的支持

## 11. 作者

本仓库的实车代码与灯板固件由以下同学共同完成：wayfarer-nova（GitHub）、Yan Hong、Dai Wenxuan、Tan Dehua（拼音）。
