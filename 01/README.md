# 01 · srmajor-钓鱼机械臂｜从不空军
团队共同成果 · 刘禄成、吴峻瑶、赵庆涵、于谦

为保留原始目录和评审链接，控制程序和模型均保留在仓库根目录。

- [机械臂控制](../arm_control/) · [端侧识鱼、串口与相机](../vision_pineacam/)
- [鱼种与饵料](../docs/fish_bait_mapping.md) · [运行环境](../docs/sdk_setup.md) · [实测记录](../logs/)
- [原始版本](https://github.com/llc2r/srmajor-fishing-arm/tree/00935ff72e83ca9c35606bb0d4b642251b6a271a)

识鱼定饵与机械臂动作分别验证，未宣称自动咬钩检测已接入动作控制。离线回归历史日志使用原机目录，offline_tests.cmd 中的 Panthera-Handoff-project 与 Panthera3D 分别对应 handoff_core 与 panthera3d。诊断测试还需要原机采集的 motor_check_20261218_205448.jsonl。
