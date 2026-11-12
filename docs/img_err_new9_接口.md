# `img_err_new9` 接口契约

`img_err_new9` 是讯飞 ucar 教学套件（`meq` 包）里的**传统视觉巡线模块**，本仓库只调用、不分发。
它不是一个公开库，没有文档，下面是我们在实车上逆出来的接口 —— 如果你要移植到别的车/别的视觉方案，
照着这个契约实现一个同名模块，主控代码就能不改一行地跑起来。

## 1. 加载方式

节点启动时在 `main()` 里直接 `import img_err_new9`（`scripts/line_follower_traffic_with_avoid.py:2155` 附近），
并通过 `sys.path` 从 `TRAFFIC_MEQ_ROOT`（默认 `~/ucar/ucar4_ws/src/meq`）加载：

```bash
export TRAFFIC_MEQ_ROOT=/path/to/meq     # 或者你把 meq 目录放进 PYTHONPATH
```

## 2. 模块级状态：`shared_data`

模块内有一个全局字典，主控在每个控制周期写入当前路口模式，模块据此切换识别策略：

```python
img_err.shared_data["lukou_flag"] = route_flag
# route_flag: 0 = 左环岛   1 = 右环岛   3 = 直行   （注意：没有 2）
```

映射来自 `LineFollower.set_mode()`（`scripts/line_follower_traffic_with_avoid.py:1237`）：
`{LEFT_LOOP: 0, STRAIGHT: 3, RIGHT_LOOP: 1}`。

## 3. 主入口：`get_err(frame)`

```python
(img, ERR, zhangai_flag, vision_total, huan_start_flag_now,
 right_start_x, left_start_x, jinru_flag, jinru_flag_R, _, _) = img_err.get_err(frame)
```

输入是 **BGR 图像**，且主控已经在外面做了水平翻转（`cv2.flip(img, 1)`）—— 相机倒装补偿，
所以模块内部不要再翻。

| 序号 | 名称 | 类型 | 用途 | 我们是否使用 |
|---|---|---|---|---|
| 0 | `img` | ndarray | 画了线的调试图，`--debug` 时显示 | 是（仅显示） |
| 1 | `ERR` | float | **横向误差**（像素），正负代表线在左/右 | 是，主控取反后使用（`:1589`） |
| 2 | `zhangai_flag` | int | 视觉检测到的障碍标志 | 否（用雷达） |
| 3 | `vision_total` | int | 累计视觉帧计数 | 是（判断巡线是否已稳定） |
| 4 | `huan_start_flag_now` | int | 环岛入口标志（0=前半段小转角，1=后半段大转角） | 是（环岛状态机） |
| 5 | `right_start_x` | int | 右环起始线 x 坐标 | 是（右环判定） |
| 6 | `left_start_x` | int | 左环起始线 x 坐标 | 是（左环判定） |
| 7 | `jinru_flag` | int | 进入环岛标志（已废弃） | 否 |
| 8 | `jinru_flag_R` | int | 右环进入标志（已废弃） | 否 |
| 9 | `_` | any | 未使用 | 否 |
| 10 | `_` | any | 未使用 | 否 |

**返回值必须是 11 元组**，少一个就解包报错；顺序不能变。多出来的字段请追加在末尾而不是插在中间。

## 4. 里程碑标志（魔法数字）

环岛出环判定依赖模块输出的**地面数字标志**，这是 ucar 套件的约定：

| 标志 | 含义 |
|---|---|
| `777` | 左环岛出口 |
| `666` | 右环岛出口 |

主控并不直接读数字，而是通过 `huan_start_flag_now` / `vision_total` 的时序变化间接判断，
具体阈值见 `LOOP_EXIT_FLAG_MIN_CYCLES` 等参数（[参数说明](参数说明.md)）。

## 5. 副作用

- 模块内部会 `print` 调试信息，主控用 `suppress_stdout()`（`:185`）在静默模式下临时把 `sys.stdout` 重定向到 `os.devnull` 屏蔽掉。
- 模块是有状态的（累计帧数、环岛阶段），**不要并发调用**；主控只在 15 Hz 主循环里串行调用。

## 6. 想自己实现一个替身？

最小可用骨架：

```python
# img_err_new9.py —— 放在 TRAFFIC_MEQ_ROOT 下即可被主控加载
import cv2
import numpy as np

shared_data = {"lukou_flag": 3}
_state = {"frames": 0}

def get_err(frame):
    _state["frames"] += 1
    h, w = frame.shape[:2]
    # TODO: 你的巡线算法，返回像素级横向误差（0 = 居中）
    err = 0.0
    return (frame, err, 0, _state["frames"], 0, 0, 0, 0, 0, None, None)
```

注意：`ERR` 的符号约定是「线偏左为正」，主控拿到后会取反；标定时先让车直着走，
确认 `ERR` 在 0 附近抖动，再调 `kp/kd`。