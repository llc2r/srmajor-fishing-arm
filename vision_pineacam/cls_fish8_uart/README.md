# 松果 CAM 八类分类与串口输出

本包使用 MaixHub 导出的 `model_337575.mud` 图像分类模型，将类别编号 0–7 映射为串口文本 `001`–`008`。同一类别连续 3 帧确认后发送一次。连续 20 帧低于置信度阈值后，重新允许同类再次触发。

## 先运行验证

1. 在电脑上解压这个部署包。
2. 打开 MaixVision，并按 MaixCAM2 快速开始说明连接松果 CAM。
3. 在设备文件管理器创建目录 `/root/models/maixhub/337575/`。
4. 将下列三个模型文件上传到该目录，保留文件名且放在同一个文件夹。
   - `model_337575.mud`
   - `model_337575_npu.axmodel`
   - `model_337575_vnpu.axmodel`
5. 在 MaixVision 打开本包里的 `main.py`，连接设备后运行。成功时屏幕会显示识别类别与置信度，控制台会打印类别映射和 `UART2 TX: 00x`。

## 外接串口接线

本程序使用 UART2，端口 `/dev/ttyS2`，波特率 115200。它避开设备日志中 MaixVision 通信默认使用的 UART4。

- 松果 CAM 的 `B0 / UART2_TX` 接外部控制器 RX。
- 松果 CAM 的 `B1 / UART2_RX` 接外部控制器 TX。
- 两边 GND 共地。
- 设备 IO 为 3.3V TTL。若外部控制器 TX 是 5V，先加电平转换。

实际连接器上的物理脚位请按松果 CAM / PMOD 标识复核。接好后控制器应按行接收 `001\n` 到 `008\n`。如果控制器固定读取 3 字节，可在 `main.py` 将 `serial_port.write_str(code + "\\n")` 改为 `serial_port.write_str(code)`。

## MaixVision 离线应用安装

解压后的项目文件夹包含 `app.yaml`、`main.py` 和三个模型文件。可在 MaixVision 打开该项目，连接设备后使用左下角“安装”功能打包并安装应用。在线运行阶段使用第一节的模型上传目录，整包应用安装阶段让 `main.py` 与三个模型文件保持在同一个项目目录中。

## 本模型和旧 YOLO Demo 的差异

- 这是 `nn.Classifier` 图像分类模型，输入为 224×224 RGB，全画面只返回一个最高分类别。
- 它不是 YOLO 目标检测模型，不会画出鱼的检测框，也无法同时定位多条鱼。
- 原始 MaixHub `main.py` 使用 `comm.CommProtocol` 上报分类结果，不会向外接控制器发送串口代码。本包的 `main.py` 改为 UART2 输出 `001`–`008`。
- 旧 Demo 使用 `nn.YOLO11`、5 类映射和占位路径 `/root/models/fish5.mud`，不适用于这个分类模型。
- MaixCAM2 的 Maix Comm Protocol 默认使用 UART4（A21/A22、`/dev/ttyS4`）。用户串口若也打开 UART4，会释放或中断默认 MaixVision 通信。本程序因此使用 UART2（B0/B1、`/dev/ttyS2`）。
- 模型报告记录 48 张验证图片且验证准确率为 100%。该数字只代表导出报告中的验证集，真实水面、反光、距离和背景下效果仍要实拍验证。

## 类别顺序

| 模型类别 ID | 标签 | 串口输出 |
|---:|---|---|
| 0 | 小红鱼一号 | 001 |
| 1 | 小红鱼二号 | 002 |
| 2 | 彩虹三号 | 003 |
| 3 | 彩虹四号 | 004 |
| 4 | 小黑鱼2号 | 005 |
| 5 | 彩虹一号 | 006 |
| 6 | 彩虹二号 | 007 |
| 7 | 小黑鱼一号 | 008 |

## 官方文档

- [MaixVision 使用、文件管理和应用安装](https://wiki.sipeed.com/maixpy/doc/zh/basic/maixvision.html)
- [MaixPy 图像分类](https://wiki.sipeed.com/maixpy/doc/zh/vision/classify.html)
- [MaixPy 应用开发和安装](https://wiki.sipeed.com/maixpy/doc/zh/basic/app.html)
- [MaixCAM2 快速开始](https://wiki.sipeed.com/maixpy/doc/zh/README_MaixCAM2.html)
- [UART 示例](https://github.com/sipeed/MaixPy/blob/main/examples/peripheral/uart/comm_uart.py)
- [MaixCAM2 UART2 与 Comm Protocol 源码](https://github.com/sipeed/maixcdk/blob/main/components/comm/src/maix_comm_protocol.cpp)
