# smart-factory-ucar-2026 v1.0.0

2026 年第 21 届全国大学生智能汽车竞赛 · 讯飞创意组 · 智慧工厂赛项

**成绩**：区域选拔赛 二等奖 · 国家级 优秀奖

## 这个版本包含什么

- `scripts/line_follower_traffic_with_avoid.py`：巡线 + 环岛 + 锥桶避障主节点，红绿灯用「YOLOv5 + 白箭头几何」双层判定
- `scripts/line_follower_nav_guo.py`：国赛总控，负责生产区厂牌识别、贴墙对齐定点停车、仿真协同、红绿灯前交接
- `scripts/car_test_client.py`：与仿真电脑通信的客户端（`START_GAZEBO---<类别>` / ack / `/result_all`）
- `light_flow/`：灯板固件（CSK5060 + WS2812B）的自写源码与对厂商 MarsSDK 的 patch
- `config/`：move_base / TEB 调参与 launch，赛场实测版本
- `docs/`：国赛流程、子任务1 接口、参数说明、`img_err_new9` 接口

## 附件（权重，不在 git 里）

| 文件 | 大小 | SHA-256 | 用途 |
|---|---|---|---|
| `best_traffic_v5_compat.pt` | 14,823,114 B（14.1 MB） | `53f0f57bfe220abdb8887b8e060789dccfa7938ac2ce97cd769adf1968d2ab6f` | 红绿灯 4 类：`0 left` / `1 red` / `2 right` / `3 straight` |
| `sign_pc_v4_compat.pt` | 14,760,369 B（14.1 MB） | `114c0c4cdec4ab86df1135a698dd40bf10bb4e3987b19e4f18124ed16139c97e` | 生产区厂牌 3 类：`0 sign_commodity` / `1 sign_electronics` / `2 sign_food` |

两个文件都是 YOLOv5s（输入 320）训练出的 checkpoint，`_compat` 表示为兼容车端 Python 3.6 / torch ≤ 1.10 重新序列化过。

## 校验

```bash
sha256sum best_traffic_v5_compat.pt sign_pc_v4_compat.pt
```

输出的哈希应与上表一致。

## 使用

```bash
cp best_traffic_v5_compat.pt sign_pc_v4_compat.pt $UCAR_HOME/yolov5-v1.0/weights/
export TRAFFIC_WEIGHTS=$TRAFFIC_YOLO_ROOT/weights/best_traffic_v5_compat.pt
export SIGN_WEIGHTS=$TRAFFIC_YOLO_ROOT/weights/sign_pc_v4_compat.pt
```

⚠️ **类别顺序不要换版本**：`best_traffic_v1.pt` / `best_traffic_v3.pt` 的顺序是 `red / left / straight / right`，和代码里硬编码的 `TRAFFIC_CLASSES` 相反，混用不会报错但标签会错位。

## 许可

- 代码：[MIT](../LICENSE)
- 权重：随本 Release 单独发布，可自由用于学习与二次开发；训练使用的是 [YOLOv5](https://github.com/ultralytics/yolov5)（GPL-3.0），本仓库未复制其源码
- 数据集：未公开（自采 + 自标，含赛场场景，出于隐私与合规考虑不发布）；想复现请按上面列出的类别自行采集标注
- 厂商 SDK（`ucar_controller`、`img_err_new9`、讯飞 MSC 语音、MarsSDK）版权归原厂，未包含在本仓库

## 已知限制

- 场地坐标（导航点、停车矩形、环岛退出时间）是针对我们这张地图标定的，换场地必须重测
- 总控与巡线是两个进程，靠 `os.execv` 接力，日志会断成两段
- 依赖厂商 `img_err_new9` 传统视觉模块与 ucar 底盘驱动，没有它们节点能起但巡线/识别会退出