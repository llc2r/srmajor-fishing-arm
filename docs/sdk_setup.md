# 运行环境与 SDK 复现指南

本仓库**不含**上游大型二进制安装包与 1.3 GB Conda 环境；请按以下步骤在 Windows 10/11 x64 上重建运行时。

## 1. 拉取官方 Windows SDK

```powershell
git clone --depth 1 --branch Windows https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git runtime/Panthera-HT_SDK-Windows
```

实测兼容 commit：`24014d2c38b1ed7f96ae7b48da449602dd9f743a`。

## 2. 中文路径兼容说明

1. `urdfdom` / `hpp-fcl` C++ 解析器在 Windows 下无法打开含中文的路径。若工程位于中文目录（例如 `D:\黑客松\...`），请建立纯英文 NTFS 目录联接（例如 `mklink /J D:\PHT "D:\黑客松\Panthera3D_20261219_v3"`），并把 `Panthera_lib/__main__.py` 第 16 行的 `Path(__file__).resolve().parents[2]` 改为 `Path(os.path.abspath(__file__)).parents[2]`。
2. `hightorque_robot` 使用 `yaml-cpp` 读取临时目录生成的 `robot.yaml`。若 Windows 用户名为中文，请在启动前将 `TEMP` / `TMP` 重定向至纯英文目录（如 `D:\PHT\runtime\tmp`）。

## 3. 创建 Python 3.10 + Pinocchio 环境

```powershell
micromamba create -y -p D:\PHT\runtime\py310 -c conda-forge --override-channels `
  python=3.10 pinocchio=3.2.0 numpy=1.26.4 scipy=1.15.2 "pyyaml>=6.0,<7.0" pip

D:\PHT\runtime\py310\python.exe -m pip install "numpy==1.26.4" "osqp==1.1.3" "pyserial>=3.5" "opencv-python==4.10.0.84" pillow
D:\PHT\runtime\py310\python.exe -m pip install --no-deps `
  D:\PHT\runtime\Panthera-HT_SDK-Windows\panthera_python\motor_whl\hightorque_robot-1.0.0-cp310-cp310-win_amd64.whl `
  D:\PHT\runtime\Panthera-HT_SDK-Windows\panthera_python\motor_whl\panthera_ht-1.0.0-py3-none-any.whl
```

> 请勿通过 `pip` 另装同名 `pin` 包覆盖 Conda 版本的 `pinocchio`。

## 4. 三台松果 CAM 图传服务部署

1. 复制 `vision_pineacam/mjpeg_stream/cameras.example.json` 为本地 `cameras.json`（已被 `.gitignore` 忽略），填入实际局域网 IP。
2. 将 `cam_server_maix.py` 上传至每台 MaixCAM2 的 `/root/cam_server_maix.py`，并部署 `panthera-cam.service`：
   ```bash
   systemctl daemon-reload
   systemctl enable --now panthera-cam.service
   ```
3. 注意退出设备屏幕上自带的「相机」App，避免占用传感器。
