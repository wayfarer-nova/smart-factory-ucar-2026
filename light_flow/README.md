# 红绿灯灯板（赛道端 16×16 点阵）

> 2026 讯飞创意组「智慧工厂」赛项里放在路口的那块指示灯：**语音说一句就换灯态**，
> 车端只用摄像头看它，两者之间没有任何电气或网络连接。

## 1. 它在比赛里干什么

路口的放行方向是随机的，现场由裁判（或队员）用语音指定，我们这块灯负责把它显示出来：

```
"设置为直行" ─┐
"设置为左转" ─┼─► 绿色箭头 2 s ─► 黄色 2 s ─► 红色 2 s ─┐
"设置为右转" ─┘                                      │
      ▲                                              │
      └──────────────  循环，直到换指令  ◄────────────┘

"设置为红绿灯" ─► 常亮红
"关灯"        ─► 全灭
```

车端在 [scripts/line_follower_traffic_with_avoid.py](../scripts/line_follower_traffic_with_avoid.py) 里用 YOLOv5 认箭头和红/黄/绿，
认到方向后选「左环岛 / 直行 / 右环岛」。**灯和车不通信**——这正是赛项要考的点：车必须自己看懂灯。

## 2. 硬件

| 部件 | 说明 |
|---|---|
| 主控 | 讯飞 CSK5060 / CSK5062（Mars RISC-V 语音套件），官方 MarsSDK |
| 显示 | 16×16 = 256 颗 WS2812B，单线串接，做成一块方形点阵 |
| 驱动方式 | 不用 PWM 定时器，直接用 SPI 位编码：1 个灯珠 24 bit 颜色 → 24×3 个 SPI 位 → 每灯 9 字节 |
| 接线 | SPI0 复用 `PAD_A10` / `PAD_A3`（`CSK_IOMUX_FUNC_ALTER4`），数据线接灯板 DIN；5 V 供电 |
| 刷新 | 一帧 256×9 + 96 字节（尾部 96 字节 0 当复位），2.25 MHz、DMA 发送，约 10 ms 内刷完 |

硬件（原理图 / PCB / BOM）是我们自己画的，**未随本仓库发布**，需要的话开 issue 或看队伍主页。

## 3. 软件结构与数据流

```
语音唤醒 ─► 关键词识别 ─► ls_app_cfg_mgr.c 比较拼音串 ─► 写 Cmd_flag
                                                          │
                              Timer 每 5 ms 轮询 ─────────┘
                                    │  (状态推进按 GPT0 的 2 s 节拍)
                                    ▼
                    WS2812B_Straight / Left / Right / yellow / Red / OFF
                                    │
                                    ▼
                             SPI0 → WS2812B 点阵
```

`Cmd_flag` 是整个固件唯一的「业务变量」，约定如下（**注意编号和 YOLO 类别不是一套**）：

| 语音关键词（拼音串） | 中文 | Cmd_flag | 显示 |
|---|---|---|---|
| `she zhi wei zhi xing` | 设置为直行 | 1 | 直行箭头 → 黄 → 红，2 s 一步循环 |
| `she zhi wei zuo zhuan` | 设置为左转 | 2 | 左转箭头 → 黄 → 红，2 s 一步循环 |
| `she zhi wei you zhuan` | 设置为右转 | 3 | 右转箭头 → 黄 → 红，2 s 一步循环 |
| `she zhi wei hong deng` | 设置为红绿灯（红灯） | 4 | 常亮红 |
| `guan deng` | 关灯 | 5 | 全灭 |

对照车端 YOLO 的类别：`0 left / 1 red / 2 right / 3 straight`——**两套编号不同，别混用**。
（`Cmd_flag` 里 1 是直行，YOLO 里 3 才是直行。）

## 4. 本仓库放了什么

```
light_flow/
├─ src/                         自写应用层，直接丢进 SDK 的 source/
│  ├─ MySPI.c / .h              SPI0 初始化与发送（模式 0、8 bit、MSB、DMA、2.25 MHz）
│  ├─ Timer.c / .h              GPT0 2 s 节拍 + 5 ms 轮询的状态机（本文件的 §1 流程）
│  └─ WS2812B.c / .h            16×16 帧表 + SPI 位编码（箭头、红、黄、灭）
└─ patches/
   └─ 0001-voice-command-and-lamp.patch   对厂商 SDK 两个文件的改动（见 §5）
```

**没有**放：MarsSDK 本体、语音识别模型、提示音 mp3、烧录工具链——这些是讯飞套件自带的，
从官方渠道获取（见 [NOTICE](../NOTICE.md)）。我们只发布自己写的部分，见 §7。

## 5. 对厂商 SDK 的两处改动

见 [patches/0001-voice-command-and-lamp.patch](patches/0001-voice-command-and-lamp.patch)，对 `mars-sdk` 原版（`MarsSDK_product/mars-sdk.zip`）只动了两处：

1. `source/main.c`：加 `MySPI.h / WS2812B.h / Timer.h` 头文件，定义 `Cmd_flag` 与 5 个调试用的 `*_Init_Flag`，
   在 `main()` 进死循环前调用 `WS2812B_Init(); MySPI_Init_State(); Timer_Init();`，
   并把 `ALGO_RAM_INST_MEM_SIZE` 从 113792 调到 100000（腾内存给灯帧缓冲）。
2. `source/listen/app/ls_app_cfg_mgr.c`：`extern volatile uint8_t Cmd_flag;`，
   在关键词命中处加 5 个 `keyword_compare()` 分支，把「设置为直行/左转/右转/红绿灯、关灯」翻译成 `Cmd_flag` 的 1–5。

其余厂商文件（`appinc.h`、`source/CMakeLists.txt`、`tone.*`、`listen/` 的其它部分）都没动。
`source/CMakeLists.txt` 本身就是 `file(GLOB_RECURSE ... "*.c" "*.S")`，**新增的 .c 会自动参与编译**，不用改构建脚本。

## 6. 编译与烧录

```bash
# 1) 拿官方 SDK，解压出 mars-sdk/
# 2) 放入自写代码（覆盖？不覆盖，6 个文件都是新增的）
cp light_flow/src/*.c light_flow/src/*.h  mars-sdk/source/
# 3) 打补丁（或在 IDE 里手工照 patch 改那两处）
cd mars-sdk && git init -q . && git add -A && git commit -qm base
git apply ../light_flow/patches/0001-voice-command-and-lamp.patch
# 4) 编译
./build.sh          # Windows 用 build.bat
# 5) 打包 + 烧录：pack_img.sh 生成镜像，用 SDK tools/ 下的 JLink(JFlash + MARS.FLM) 或串口工具烧
```

上电后串口能看到 `Timer Init Ok`；每次换灯态会打印 `Timer cmd: 1`…`5`，可用来确认语音识别有没有命中。

## 7. 可调参数与已知问题

| 想改什么 | 改哪里 |
|---|---|
| 每步时长（默认 2 s） | `Timer.c` 的 `TIMER_PERIOD_COUNT 1484375`（PCLK/128，PCLK 95 MHz → 2.000 s），改小变快 |
| 箭头/整屏图案 | `WS2812B.c` 的 16×16 指针表：`Turn_Straight / Turn_Left / Turn_Right / Red_Stop / yellow_wait / Light_Off` |
| 亮度/颜色 | 同文件的基色字节数组 `Greed / Red / yellow`（三字节一串，按 WS2812B 的 GRB 顺序编码） |
| 语音词 | `ls_app_cfg_mgr.c` 里的拼音串，必须和语音模型的关键词表一致，否则识别不到 |

已知问题（都是现场代码的原样，没为了好看去改）：

- 箭头→黄→红是**无限循环**，不会停在红；车端只能靠「看的那一瞬间」判断，所以车端做了多轮跨灯态确认。
- `WS2812B.c` 里帧拷贝循环写成 `for (j = 0; j <= 256; j++)`，比数组长度多刷一组 0（多 9 字节），无害，想干净可以改成 `< 256`。
- 语音识别对环境噪声敏感，现场要靠安静 + 近距离。

## 8. 许可

`light_flow/src/` 与 `patches/` 是本项目原创，随本仓库以 MIT 发布。
MarsSDK 及其它厂商代码版权归讯飞，**不在本仓库分发**；patch 只含我们改动的那几行，用于在有 SDK 的机器上复现。