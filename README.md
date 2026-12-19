# srmajor-钓鱼机械臂 · 团队项目索引

| 编号 | 项目入口 | 分工 | 评审材料 |
|---|---|---|---|
| [01](01/) | [从不空军 · 钓鱼机械臂](01/) | 全队共同完成 | [控制](arm_control/) · [视觉](vision_pineacam/) · [日志](logs/) |
| [02](02/) | [远旅 YUANLV](02/) | 吴峻瑶主导 | [网站与执行实据](https://github.com/llc2r/-) |
| [03](03/) | [数学科研 · A308394](03/) | 赵庆涵主导 | [Lean 主证明](03/proofs/oeis-a308394.R1.H1.lean) · [验算记录](https://github.com/lefttosolve2/open-math-agents/actions/runs/50484255493/job/155772764775) |
| [04](04/) | [SRBot](04/) | 于谦主导，赵庆涵共同主力 | [实机视频](04/SRBot.mp4) · [积木程序](04/) |
| [05](05/) | [潮选 TidePick 4.0](05/) | 刘禄成主导 | [前后端与测试](https://github.com/llc2r/-2) |

以上是团队作品导航。01 保留原始工程路径，02 和 05 用 Git 子模块固定独立仓库版本，网页可直接打开对应链接。各项目沿用各自的来源署名与许可。

---

# 从不空军 · Never Blank Fishing

> **HackFlows S1 黑客松（青岛站）· 硬件方向作品**  
> 基于 **OpenBMB 松果 CAM（Sipeed MaixCAM2）× 3** 与 **HighTorque Panthera-HT 六轴开源机械臂** 的 AI 具身智能钓鱼原型系统。

---

## 项目简介

「从不空军」尝试用 **端侧离线视觉感知 + 仿人六轴运动控制** 解决传统钓鱼中「不知道什么鱼配什么饵」「抛竿压腕靠手感」「长时间盯漂累」的三大痛点：

- **识鱼定饵（端侧 NPU 纯离线）**：自采 **477 张** 鱼类图像（小金鱼 / 小彩鱼 / 小黑鱼 3 大系列共 **8 类**），在松果 CAM 上离线部署 `YOLOv5` 目标检测与图像分类模型，每 3 秒通过 `UART2`（`/dev/ttyS2`，`115200 bps`）输出鱼种编码 `001`–`008` 并匹配专属饵料配方。
- **三视角实时监控**：两台全局机位（`cam1` / `cam2`）+ 一台腕部第一视角（`cam3`），通过 `systemd` 自启 HTTP/MJPEG 服务稳定推流 `640×480 @ ~22–23 FPS`。
- **拟人甩竿与压腕（实机验证）**：基于 `Pinocchio 3.2.0` 10 点碰撞/桌面高度预检与五次多项式插值，完整实机跑通「柔性夹爪稳抱鱼竿 → 展开 → 蓄力后拉 → **尾端加速 + 压腕甩竿** → 观漂微动 → **提速扬竿 + 尾端压腕** → 遛鱼轻挑 → 平稳折回」，全程 **7 路电机零故障、零滑脱**。

---

## 实拍腕部视角（`cam3`）

| 初始夹紧垫层竿柄（`+0.4354 rad`, `-0.747 Nm`） | 三轮高速压腕测试折回后（`+0.2802 rad`, `-0.75 Nm`） |
| :---: | :---: |
| ![grip](docs/assets/cam3_grip_hold.jpg) | ![post_round3](docs/assets/cam3_post_round3_hold.jpg) |

---

## 目录结构

```text
never-blank-fishing/
├── vision_pineacam/
│   ├── yolo5_fish8_uart/        # 8 类鱼 YOLOv5 板端检测 + UART2 串口输出 (model-337629)
│   ├── cls_fish8_uart/          # 8 类鱼图像分类板端部署 (model-337575)
│   └── mjpeg_stream/            # 三路松果 CAM 25 FPS MJPEG 推流服务与 systemd 配置
├── arm_control/
│   ├── panthera3d/              # 3D 数字孪生操控台、21 组抛鱼线轨迹、展示状态机与回归测试
│   ├── handoff_core/            # 机械臂基础控制模块与已验证基线 verified-grip-v1
│   └── field_scripts/           # 实机三轮渐进测试脚本 (夹竿 / 展开 / 提速 / 尾端加速压腕)
├── docs/
│   ├── fish_bait_mapping.md     # 8 类鱼与专属饵料对照表 (UART2 编码 001–008)
│   ├── arm_diagnosis_report.md  # 首次展开失败离线复现与根因诊断报告
│   ├── progress_summary.md      # 项目里程碑总览
│   ├── sdk_setup.md             # Windows Python 3.10 + Pinocchio + SDK 复现指南
│   └── assets/                  # 腕部相机实拍图
└── logs/                        # 离线 40 项回归与实机三轮测试原始日志
```

---

## 核心实测指标

### 1. 松果 CAM 端侧模型（纯离线 NPU）

| 模型 | MaixHub ID | 参数量 | 输入 / 架构 | 最佳验证集表现 |
| --- | --- | ---: | --- | --- |
| 8 类鱼图像分类 | `model-337575` | ~223 万 | 分类 | `val_acc = 1.0` |
| 8 类鱼目标检测 | `model-337629` | ~704 万 | `224×224×3` / YOLOv5 | epoch 90，`val_acc = 82.6%` |

### 2. Panthera-HT 六轴机械臂三轮实机测试（全程零故障、零滑脱）

| 轮次 | 动作特征 | 展开 | 后拉抬升 | 甩竿耗时 / 峰值力矩 | 中鱼扬竿 / 压腕 | 夹爪稳态变化（`-0.75 Nm`） |
| --- | --- | ---: | ---: | --- | --- | --- |
| 第 1 轮 | 首次夹竿 + 低速 `0.55 rad/s` 全流程 | `24.0 s` | `4.13 s` | `3.84 s` / `6.13 Nm` | `2.80 s`（`0.55 rad/s`） | `+1.1982 → +0.3695 rad` |
| 第 2 轮 | 缩短鱼线 + 适度提速 `0.78 / 0.72 rad/s` | `20.33 s` | `4.13 s` | **`2.72 s`** / **`5.81 Nm`** | `2.16 s`（`0.72 rad/s`） | `+0.2966 → +0.2865 rad` |
| 第 3 轮 | 抬升提速 + **尾端加速 + 压腕** | **`15.13 s`** | **`2.59 s`** | 前段 `1.60 s` → 尾端 **`1.83 s`**（`J4 → -44.9°`）/ `5.91 Nm` | 扬竿 `2.45 s` → 压腕 **`0.76 s`**（`J4=+2.7°`） | `+0.2859 → +0.2802 rad`（漂移仅 `0.33°`） |

> 全部关键段均通过 `Pinocchio` 10 点碰撞与桌面高度预检（连杆间隙 `≥ 13.76 mm`，离桌高度 `≥ 74.48 mm`）。  
> 离线回归：`Panthera_lib doctor` PASS、基础 28/28 OK、展示 12/12 OK、`offline_http_check.py` OK、`verified-grip-v1` SHA-256 4/4 一致。

---

## 快速开始

详见 [docs/sdk_setup.md](docs/sdk_setup.md)。简要步骤：

1. 安装 `HighTorque-Robotics/Panthera-HT_SDK`（`Windows` 分支）与 Python 3.10 + `pinocchio=3.2.0` 环境；
2. 复制 `arm_control/panthera3d/cameras.example.json` 为 `cameras.json` 并填入你的三台松果 CAM IP；
3. 双击 `arm_control/panthera3d/offline_tests.cmd` 跑离线回归；
4. 确认现场清场、底座锁紧与急停可用后，启动 `live_dashboard.py`（默认只读锁定），再按步骤运行 `field_scripts/stage1_grip.py` ～ `stage5_tail_accel_wrist_press.py`。

---

## 当前边界与后续规划

- 目前「端侧 8 类鱼识别 + `UART2` 定饵」与「三路监控 + 六轴机械臂拟人甩竿压腕」两大核心链路均已各自完成**实机验证**；下一步将把松果 CAM 的鱼种编码和浮漂/竿梢咬钩检测正式接入机械臂动作状态机，实现端到端闭环。
- 后续计划补充负样本以降低非鱼物体误检，并将两段式尾端加速升级为单一连续非对称速度曲线。
- **安全提示**：`Follower.yaml` 中 `exit_motor_brake_flag: true`，程序退出时电机会释放刹车；实机运行前务必清空扫掠区、留足腕部相机线缆余量，并保留硬件急停。

## License

MIT License
