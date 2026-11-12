# 开源发布清单

把「比赛代码」变成「别人能用的开源项目」，其实只有三件事：**先把版权弄清楚**、**把不能公开的东西剔掉**、
**让仓库能被陌生人跑起来**。代码本身不用重写。

下面按顺序做，勾完就能推。

---

## 第 0 步：先把合法性问清楚（最重要，别跳）

- [ ] **队友同意**。这是团队作品，署名和许可证要所有人点头。建议 README 里写「作者：A、B、C」，LICENSE 用队伍名。
- [ ] **学校/学院态度**。多数学校鼓励，但有的会要求走「成果登记」。发之前问一句指导老师，成本 5 分钟。
- [ ] **比赛规则**。查《竞赛规则》里关于「参赛作品知识产权」「赛后公开」的条款。通常赛后开源是允许甚至鼓励的，
      但**赛程未结束前不要公开**（会被判违规或取消资格）。
- [ ] **厂商代码边界**。这是最容易出事的地方：
      - `ucar_controller`、`ucar_nav`、`meq`/`img_err_new9`、雷达驱动 —— **版权不是你的，不能推**；
      - YOLOv5 源码 —— GPL-3.0，推了就得整个仓库 GPL；
      - 训练权重 —— 你的，但可能涉及数据集版权（如果数据来自比赛场地，慎发）。
- [ ] **赛事 PDF、秩序册、规则文件** —— 版权归组委会，从仓库删掉（你现在这份 zip 里就有两个）。

> 结论：本仓库只放 `scripts/` + `config/` 这种「自己写的」部分，厂商件用文档描述接口，权重走 Release 或不发。

## 第 0.5 步：分清三层代码（「只开源我们参赛用的代码」的判定方法）

开源不是「把整个工作空间传上去」，按版权归属分三层，只发中间那层：

| 层 | 典型内容 | 版权 | 处理 |
|---|---|---|---|
| ① 底层驱动 / SDK | `ucar_controller`（底盘）、`meq`/`img_err_new9`（视觉）、讯飞 MSC 语音 SDK、`ydlidar` | 厂商 | ❌ 不发。除非厂商仓库开源且带许可证，否则默认「保留所有权利」 |
| ② 你们的策略 / 感知 / 标定 | 主控节点、状态机、避障时序、move_base/TEB 的 yaml、launch 组合 | 你们 | ✅ 直接发 —— 这就是本仓库 |
| ③ 第三方算法框架 | YOLOv5 源码（`E:\yolov5-v1`） | Ultralytics，**GPL-3.0** | ⚠️ 单独放、单独许可，不要混进 MIT 仓库 |

### 「官方写的、学长改了一部分的」怎么算

- 判断依据是**版权归属**，不是谁敲的键盘。厂商代码的修改版 = 厂商代码的**衍生作品**，版权仍在厂商；
  学长只对「他改动的那几行」有权利，不能让整份文件变成你们的。
- 好消息：我核对过比赛包（11453 个条目、4184 个非 build 文件），里面**只有 launch / yaml / py 脚本**，
  没有任何 `ucar_controller` / `meq` / `img_err_new9` 的源码或二进制。也就是说你手上**没有**一份厂商源码等着发，
  学长改的驱动如果只存在于车上，它天然不在发布范围内 —— 这个风险本来就绕开了。
- 真正需要当心的只有一处：`实体小车工作空间下相关重要代码文件\语音唤醒加提取模块\` 是**讯飞 MSC 离线语音 SDK**
  （`libmsc.so`、`qisr.h`、`msp_cmn.h` 等），明确属于第三方，**不要**提交。

### 如果确实想公开学长对厂商代码的改进

按推荐度排序：

1. **查 SDK 许可证**。ucar 套件不少版本在 Gitee/GitHub 公开且为 BSD/Apache，那就 fork 后按它的许可发，保留版权头。
2. **只发改动说明**。写 `docs/底盘改动说明.md`：改了哪个参数、哪个话题、哪个回调、为什么 —— 复现思路足够，不发代码。
3. **拿书面许可**。让厂商回一封「允许非商业开源」的邮件，存档并在 `NOTICE.md` 里引用。

### 视觉部分（`E:\yolov5-v1`）要单独处理

- 该目录是 Ultralytics YOLOv5 的本地副本（`LICENSE` 为 GPL-3.0），但 `detect.py` 等脚本的
  **Ultralytics 版权头被删掉了**（第 1 行直接是 `# coding=utf-8`，原版是 `# YOLOv5 🚀 by Ultralytics, GPL-3.0 license`）。
  再分发必须保留版权声明与许可证，原样推上去属于许可证违规。
- 三种干净做法：
  - **A（最省事）** 不发 vision 代码，只发权重，README 里给官方 `detect.py` 的调用命令；
  - **B（推荐）** 单独建 `vision/` 子目录或独立仓库：恢复版权头 + 附 GPL-3.0 LICENSE + README 注明 derivative，
    主仓库继续 MIT —— 两个独立作品，互不传染；
  - **C** 整个仓库改 GPL-3.0（一个仓放全部东西）。
- 权重目录 3.8 GB 不要进 git，只把实际用的 `best_traffic_v1.pt`（约 14 MB）放 Release。

## 第 1 步：选许可证

| 许可证 | 适合 | 代价 |
|---|---|---|
| **MIT**（默认推荐） | 随便用、随便改，只保留版权声明 | 别人可以闭源商用，你无法约束 |
| **Apache-2.0** | 想要专利授权条款、企业友好 | 文件更长，要带 NOTICE |
| **GPL-3.0** | 你引用了 GPL 代码（如把 YOLOv5 源码抄进来） | 传染：任何衍生作品都必须开源 |

本仓库已按 **MIT** 生成 `LICENSE`。要换：

1. 改 `LICENSE` 文件末尾的版权行（`Copyright (c) 2026 嘉兴大学 知轶讯飞一队`）；
2. 换掉正文（GitHub 建仓时可直接选模板）；
3. README 第 9 节同步改。

## 第 2 步：剔除不能公开的 / 没必要的

按这个清单过一遍（本仓库的 `.gitignore` 已经挡住大部分）：

- [ ] 编译产物：`build/`、`devel/`、`*.o`、`*.so`、`__pycache__/`
- [ ] 大文件：`*.bag`、视频、地图 `*.pgm`（除非很小且必要）
- [ ] 权重：`*.pt`、`*.onnx` —— 走 Release 附件，不进程
- [ ] 个人信息：`/home/xxx`、内网 IP、WiFi 密码、微信/QQ 路径、绝对路径截图
- [ ] 注释里的抱怨、TODO 里点名的人、调试用的临时 `print` 大量噪声
- [ ] 赛事 PDF、秩序册、别人给的资料
- [ ] 密钥/token：`grep -ri "password\|secret\|token\|appid" .` 过一遍（本仓库扫过，干净）

> 有个细节：源码里硬编码的 `/home/ucar/...` 不是「隐私」，是「可移植性」问题。
> 本仓库已把它改成 `UCAR_HOME` / `TRAFFIC_YOLO_ROOT` / `TRAFFIC_MEQ_ROOT` 环境变量，默认值仍是教学车布局，老机器不用改。

## 第 3 步：让陌生人能跑起来

README 至少要回答五个问题（本仓库已按这个结构写好）：

1. 这是什么、跑在什么硬件上？
2. 依赖怎么装？
3. 怎么运行（复制就能用的命令）？
4. 关键参数在哪、怎么调？
5. 跑不起来时，缺的是什么（厂商模块/权重）？

再加一个 `NOTICE.md` 说清第三方边界，一个 `requirements.txt` 说明 pip 侧依赖 —— 这两样最能体现「作者知道自己在开源什么」。

## 第 4 步：建仓库、提交

```bash
cd smart-factory-ucar-2026
git init -b main
git add -A
git commit -m "feat: 智慧工厂赛项实车控制代码开源

- 红绿灯 YOLOv5 识别与多轮确认选路
- 环岛/直行分段状态机与 PID 巡线
- 雷达触发麦克纳姆横移避障（含环岛计时补偿）
- move_base + TEB 导航参数与 launch

来源：2026 年第 21 届全国大学生智能汽车竞赛 讯飞创意组"
```

提交前自检：

```bash
git status --short          # 有没有意外的大文件
git ls-files | Measure-Object -Line     # 文件数，几十个比较正常，上千说明 build/ 漏了
git count-objects -vH       # 仓库体积，>50MB 就要清理历史
```

如果已经误提交大文件：`git rm --cached <file>` 后重新提交；已经推到远端就得用 `git filter-repo` 清历史。

## 第 5 步：推到托管平台

**GitHub**（国际可见，简历上更好看）：

```bash
git remote add origin git@github.com:<你的用户名>/<仓库名>.git
git push -u origin main
```

**Gitee**（国内访问快，适合给同学/老师看）：同样命令，域名换 `gitee.com`。

仓库设置建议：

| 项 | 填什么 |
|---|---|
| 仓库名 | `smart-factory-ucar-2026` 或 `ucar-line-follower`（英文、小写、带连字符） |
| Description | `2026 讯飞创意组智慧工厂赛项 · 智能车视觉巡线 + 锥桶避障（ROS Melodic）` |
| Topics | `ros` `robotics` `yolov5` `line-follower` `obstacle-avoidance` `smart-car` `ucar` |
| About 网站 | 有 B 站/知乎的演示视频就填上，转化率最高的一项 |
| README 首图 | 一张车 + 赛道的实拍图，`docs/images/` 下放，README 顶部引用 |

## 第 6 步：权重与演示

- 权重（`traffic_v1.pt`）：建一个 `v1.0` Release，把权重作为附件上传，README 里给下载链接和 `sha256`。
  不要用 Git LFS 存二进制权重 —— 别人 clone 会很难受。
- 演示视频：B 站投稿后在 README 顶部放一张「点击播放」的封面图链接。
- 数据集：如果能公开，单独开一个 `dataset` 仓库，别混在主仓库里。

## 第 7 步：发布之后

- [ ] 给仓库打 tag：`git tag -a v1.0.0 -m "比赛版本" && git push --tags`
- [ ] 写一段 200 字的项目简介，发到知乎/CSDN/B 站。**代码仓库没人看，是因为没人知道它存在。**
- [ ] 建 issue 模板（`.github/ISSUE_TEMPLATE/bug_report.md`），说明「缺厂商模块跑不起来」不算 bug
- [ ] 简历里写：`github.com/xxx/yyy — 2026 讯飞创意组智慧工厂赛项实车控制（ROS + YOLOv5，星标 N）`
- [ ] 定期回 issue。一个有人回复的仓库，比十个死仓库有价值。

---

## 常见坑

| 坑 | 后果 | 处理 |
|---|---|---|
| 把 `build/`、`devel/` 一起提交 | 仓库几百 MB，clone 失败 | `.gitignore` + `git rm -r --cached` |
| 推了厂商代码 | 侵权，可能被要求下架 | 只留接口文档，删源码 |
| 抄了 YOLOv5 源码还用 MIT | 许可证冲突 | 换 GPL-3.0，或只 `pip`/`import` 不复制 |
| 比赛没结束就开源 | 可能违规 | 等赛程结束再公开 |
| 没写「依赖厂商模块」 | 一堆 issue 说跑不起来 | README + NOTICE 明确写死 |
| 权重没地方放 | 别人无法复现 | Release 附件 |
| 中文文件名在 Windows 上乱码 | Git 把 `\n` 弄成 `\r\n` 或路径转义 | 加 `.gitattributes`：`* text=auto eol=lf` |

想加 `.gitattributes`：

```gitattributes
* text=auto eol=lf
*.png binary
*.jpg binary
*.pt  binary
*.pdf binary
```