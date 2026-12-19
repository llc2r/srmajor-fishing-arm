# Panthera-HT 项目记录

用户已在本机实测跑通原位夹爪开合。入口为 grip.cmd，验证时的源码和校验值保存在 verified-grip-v1。运行环境为 D:\PantheraEnv\py310，SDK 在 D:\PantheraEnv\win\panthera_python。通过 VID_CAF1 枚举端口，按 USB 接口顺序选取，不写死 COM 号。

在交互式 PowerShell 中运行 .\grip.cmd。每次等待提示并核对现场，依次输入 READY、OPEN、GRIP、RELEASE。用 7 号电机的 gripper_control 控制夹爪，张开 0.80 rad，合拢 0.04 rad，重新张开 0.80 rad。速度 0.25 rad/s，最大力矩参数 0.20 N·m。等待输入时持续查询反馈，只重试状态读取。七路反馈需新鲜、无故障，连续四次速度绝对值不超过 0.03 rad/s。若短暂超限后恢复，需再次确认。诊断日志为 grip_diagnostic.log。

这次实测覆盖夹爪流程，未验证带载抬升。后续运动调试使用独立入口，避免覆盖已验证版本。退出程序时电机可能失去保持力。
