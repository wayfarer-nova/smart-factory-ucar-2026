# 第三方组件与许可说明

本仓库**只包含我们自己编写的代码**（`scripts/`、`light_flow/src/` 与 `light_flow/patches/`，以及 `config/` 下的调参文件）。
下列组件是运行依赖，未随仓库分发；使用前请自行获取并遵守其各自的许可。

## 0. 代码归属说明

- `scripts/` 下的代码为本项目原创，以 MIT 发布。
- **仿真协同的 TCP 协议不是本项目原创**：`START_GAZEBO---<类别>` / ACK / RESULT 这套交互沿用 2025 赛季前序队伍的实现（`socket_server.py` 仿真端、`cs715.py` 车端）。2026 年我们按新赛题重写为独立的 `scripts/car_test_client.py`，但协议设计应归功于前序实现。
- 学长编写的 `ccss1.py` / `ccss2.py` / `ccss2_10qr.py` / `ccss3.py`（子任务1 相关）**未收录**本仓库，版权归原作者。
- 底盘/驱动层若是在厂商代码上修改而来（例如调过参数或回调），那份改动的版权链仍属于厂商，因此同样不收录 —— 我们只发布自己编写的策略层与标定文件。
- 红绿灯灯板为本项目自制（硬件自绘、固件自写），但固件跑在讯飞的 MarsSDK 上：我们发布的是 `light_flow/src/` 六个自写文件，加上 `light_flow/patches/` 里对 SDK 两处文件的改动（`main.c` 挂初始化、`ls_app_cfg_mgr.c` 把语音关键词翻译成 `Cmd_flag`）。SDK 本体、语音模型、提示音与工具链均不收录。

## 1. 讯飞 ucar 教学套件（未包含，不可再分发）

| 组件 | 用途 | 状态 |
|---|---|---|
| `ucar_controller` | 底盘驱动：`/cmd_vel` → 电机，`/odom` 回传 | 厂商提供 |
| `ucar_nav` | 导航启动文件、地图、`amcl` 配置承载包 | 厂商提供（我们只在其上做参数标定） |
| `meq` / `img_err_new9` | 传统视觉巡线模块，输出横向误差 | 厂商提供，**接口见 docs/** |
| `ydlidar` / `rf2o_laser_odometry` / `robot_pose_ekf` | 雷达驱动与里程计融合 | 开源（BSD / 各自许可） |

> `img_err_new9` 与 `ucar_controller` 的源码版权归原厂商所有，**不要**因为「比赛代码开源」就把它们一起推上 GitHub。
> 本仓库只提供调用接口说明（[docs/img_err_new9_接口.md](docs/img_err_new9_接口.md))，使用者需自行安装官方套件。

> 补充：套件里的**讯飞 MSC 离线语音 SDK**（`xf_mic_asr_offline_yh1`，含 `libmsc.so`、`qisr.h`、`msp_cmn.h` 等）
> 同属第三方，本仓库不收录。另外，若底盘驱动是在厂商代码上修改而来（例如由学长调过参数或回调），
> **那份改动的版权链仍属于厂商**，因此同样不收录 —— 我们只发布自己编写的策略层与标定文件。

### 1.1 讯飞 MarsSDK（红绿灯灯板侧，未包含）

| 组件 | 用途 | 状态 |
|---|---|---|
| `MarsSDK_product/mars-sdk` | CSK5060/5062 语音套件的 BSP、RTOS、语音识别引擎（`listen/`）、MP3 播放 | 厂商提供，**不可再分发** |
| 语音识别模型 / 唤醒词 | 关键词识别 | 厂商提供 |
| `tone/tone_buf.h` + 提示音 mp3 | 播报音 | 厂商提供 |
| 工具链（`tools/` 下的 JLink 烧录、串口工具） | 编译产物烧写 | 厂商提供 |
| 16×16 WS2812B 灯板原理图 / PCB | 硬件 | 本项目自绘，暂未整理发布 |

灯板固件的说明见 [light_flow/README.md](light_flow/README.md)。

## 2. YOLOv5（运行时依赖，未包含）

- 仓库：https://github.com/ultralytics/yolov5
- 许可：**GPL-3.0**（v5 代码）；早期 fork 可能为 AGPL-3.0，请以你实际使用的版本为准
- 本仓库只通过 `sys.path` 导入其 `utils` 模块，并加载自训练的 checkpoint，**不包含**其源码与权重

⚠️ 如果你打算把 YOLOv5 源码复制进本仓库，整个仓库就必须改为 GPL-3.0 兼容许可（MIT 不再适用）。

## 3. 训练权重（未包含）

- `best_traffic_v5_compat.pt`：红绿灯 4 类（`0 left` / `1 red` / `2 right` / `3 straight`），国赛最终版（第 5 轮，epoch 261）；`_compat` 是为兼容车端 Python 3.6 / torch ≤ 1.10 重新保存的版本
- `sign_pc_v4_compat.pt`：生产区厂牌 3 类（`0 sign_commodity` / `1 sign_electronics` / `2 sign_food`），总控子任务2 使用
- 两者都由我们用自己的数据集训练，权重文件不随仓库分发（体积与赛事合规考虑），改由 GitHub Release 附件提供：https://github.com/wayfarer-nova/smart-factory-ucar-2026/releases/tag/v1.0.0
- 想复现：自采数据 → 按上述类别标注 → YOLOv5 训练 → 导出 checkpoint（含 `model` 键）

⚠️ **类别顺序随权重版本变化，不要混用**：`best_traffic_v1.pt` / `best_traffic_v3.pt` 的顺序是 `0 red` / `1 left` / `2 straight` / `3 right`，与代码里硬编码的 `TRAFFIC_CLASSES`（v5 顺序）不一致，换错权重会静默输出错误标签。

## 4. ROS 与算法库

| 包 | 许可 |
|---|---|
| `move_base` / `costmap_2d` / `amcl` / `navfn` / `global_planner` | BSD-3-Clause |
| `teb_local_planner` | BSD-3-Clause |
| `OpenCV` | Apache-2.0 |
| `PyTorch` | BSD-3-Clause |
| `espeak` | GPL-3.0（仅作为系统命令调用，未链接） |

## 5. 赛事材料

比赛秩序册、规则补充通知等 PDF **不在本仓库内**，版权归赛事组委会，请勿转载。