# Panthera-HT 六轴机械臂 + 双松果 CAM 项目全进度归档 (2026-12-19)

本压缩包完整归档截至 2026-12-19 12:26 的全部工程代码、配置文件、实机诊断记录、3D 空间建模点云、双松果 CAM 同步实拍图、标准抛鱼线 21 组 0.5% 步进数据集、鱼竿夹持标定曲线、长时流水线展示程序与技术报告。

## 里程碑完成清单

1. **首次展开失败离线复现与根因破案（实机定量证实）**
   - 离线复现 `Panthera-Handoff.zip`（24 项基线测试 + 新增 `test_diagnosis.py` 共 28 项全通过；6×61 `关节30度离线检查.csv` 哈希 100% 复现）。
   - 审计 Windows C++ 底层 `motor_cpp` 源码，排除量化归零与 `0x0F` 查询码误判；实测 `J1` 零重力微动与 `J3` 慢速微抬，证明固件 `4.14.1` 下 `mode=15` 为阻尼/待机、`mode=10` 为位置速度控制，实测 `J3` 位置环等效刚度约 `106 Nm/rad`（折叠态 `4.26 Nm` 重力矩 + 静摩擦需要约 `0.045 rad` 稳态偏差，原 `lift.py` 仅请求 `+0.0400 rad` 导致仅抬起 `+0.0057 rad`）。
   - 详见 `docs/investigation_report.md` 及 `Panthera-Handoff-project/diag_*.jsonl`。

2. **双松果 CAM（MaixCAM2）配网与开机自启图传服务**
   - `cam1`（`maixcam2-943c`，`<CAM1_IP>:8080`）与 `cam2`（`maixcam2-80ba`，`<CAM2_IP>:8080`）已持久化联网并安装 `systemd` 自启守护服务 `panthera-cam.service`（25 FPS `/health`、`/frame.jpg`、`/mjpeg`）。
   - `Panthera3D/cameras.json` 已预留 `cam3`、`cam4` 槽位，后续接入新机位后运行 `deploy_cams.py --deploy` 或 `install_cam_service.py` 即可扩展。

3. **六轴全关节安全限位旋转 + 3D 空间建模**
   - 实机 `sweep_and_model.py --live` 完成 6 轴限位扫描（耗时 `388.2 s`，12,531 帧 50 Hz 遥测，7 路 `fault=0`），双机同步抓拍 `163/163` 帧零丢帧，导出 87,717 顶点 3D 点云 `workspace_points.ply` 与交互式 3D 轨迹网页 `orbit_3d_viewer.html`（位于 `Panthera3D/sessions/20261218_231633/`）。

4. **实时 3D 数字孪生 + 双机位实时监控 + 同进程安全操控网页**
   - `Panthera3D/live_dashboard.py`（入口 `启动实时3D监控.cmd`，`http://127.0.0.1:8765`）整合实时 3D 机械臂骨架、6 轴 3D 空间包络、7 轴实时遥测、双松果 CAM 同源 MJPEG 监控与安全操控面板。
   - 已升级为**真实墙钟五次多项式最小加加速度插值**（`MAX_VEL_CAP = 1.25 rad/s`）、支持夹爪 `0.00 ~ 1.60 rad` 与 `0.10 ~ 1.20 Nm` 限力、内置 Pinocchio 10 点碰撞与桌面高度预检及悬空退出自动折回保护。

5. **标准抛鱼线轨迹 + 面向 GX10 / A Studio 的 21 组 0.5% 步进数据集**
   - `Panthera3D/standard_cast.py` 生成 `95.0% ~ 105.0%`（0.5% 步进）21 组五次多项式轨迹（`Panthera3D/fishing_dataset/planned_20groups/`，全部通过 Pinocchio 间隙 `≥ 13.8 mm` 与桌面高度 `≥ 74.5 mm` 验算）。
   - 实机运行 `100.0%` 标准轨迹（`Panthera3D/fishing_dataset/runs/20261219_033702_live_100.0pct/`）：实测耗时 `9.355 s`（规划 `9.350 s`，误差 `+5 ms`），末端峰值线速度 **`1.249 m/s`**，双机同步抓拍 `44/44` 帧零丢帧，已生成交互式 `cast_report.html`。

6. **真实鱼竿夹持标定 + 带真鱼竿高速甩钩实测**
   - `Panthera3D/calibrate_rod_grip.py` 完成真鱼竿夹持曲线标定（`Panthera3D/rod_grip_calibration.json` 与 `rod_grip_tests/` 原始波形），确认接触角 `0.2683 rad`、稳态夹紧角 `0.016 ~ 0.019 rad`、保持指令 `0.000 rad / 0.75 Nm`。
   - 实机完成三轮渐进提速带真鱼竿甩钩（`0.48 -> 0.85 -> 1.15 rad/s`），最高轮甩竿耗时 `1.88 s`、悬臂末端峰值 **`1.05 m/s`**、中鱼扬竿 `0.81 m/s`、夹爪全程 **`0.019 rad` 零滑移未松爪**，7 路零故障。

7. **长期观览流水线自动钓鱼展示程序**
   - `Panthera3D/fishing_exhibition.py` + `启动钓鱼流水线展示.cmd` 实现带 `J1` 扇形扫水、观漂微动、中鱼扬竿、每 5 轮自动折回冷却 15 秒、50 ms 故障/18 Nm 力矩/5 次连续滑移监测及 `Ctrl+C` 平稳折回保护的长期自动展示流程，已完成双循环离线回归验证。

## 目录结构

- `PROGRESS_SUMMARY.md`：本进度总览
- `docs/investigation_report.md`：首次展开失败根因诊断报告
- `Panthera3D/`：全部核心程序、配置、3D 建模会话（`sessions/`）、双机同步快照（`snapshots/`）、标准抛鱼线 21 组数据集与实机运行报告（`fishing_dataset/`）、鱼竿标定文件（`rod_grip_calibration.json`）及新机位检查图
- `Panthera-Handoff-project/`：原机械臂基础工程源码、原始实机记录（`records/`、`lift.log`、`motor_check_*.jsonl`、`diag_*.jsonl`、`关节30度离线检查.csv`）、新增 `test_diagnosis.py` 及原样保留的 `verified-grip-v1/`

## 运行环境提醒

- 本机 Python 3.10 + Pinocchio + Panthera SDK 运行时位于 `D:\HT\Panthera-Handoff\runtime\`（体积较大未打入本进度包，迁移新电脑时配合完整 `Panthera-Handoff.zip` 的 `setup-team.cmd` 即可恢复环境）。
- 本包不含任何 Wi-Fi 密码或个人隐私文件。
