# i-Sim 智能机器人仿真平台 · V0.7

i-Sim 使用 PySide6 构建中文工作台，使用 MuJoCo 计算和渲染机器人运动。可加载本地模型、控制仿真进度、查看关节与力矩曲线、录制视频并导出 CSV。

## Linux 快速启动

准备 Python 3.12、图形桌面以及支持 OpenGL 和 EGL 的驱动。在项目根目录运行以下命令。

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-linux.lock
.venv/bin/python -m pip check
./run.sh
```

Ubuntu 上若 Qt 提示缺少 xcb-cursor 库，请安装系统包 `libxcb-cursor0`。Windows 安装见 [Windows 部署](WINDOWS_CODEX.md)。

## 第一次使用

点击「启动」或按空格运行仿真。按退格键复位，按 F 还原视角。左侧场景库提供人形机器人、肌腱驱动手臂、差速小车、曲柄滑块和石拱桥。也可以按 Ctrl+O 打开自己的 XML、MJCF 或 URDF，保留其引用的网格和纹理目录。

- 左键旋转视角，右键平移，滚轮缩放。
- 在右侧「机器人状态」查看关节数据或切换到执行器控制。
- 使用顶部「记录」「录像」「截图」保存结果，默认输出到 `output/`。

## HR705 双臂演示

仓库包含 HR705 的 XML 模型、25 个 STL 网格和配套工位。默认场景从静止姿态开始。点击「动作演示」，或在 Linux 下运行 `./run.sh --demo`，可直接观看双臂运动。右侧展开「位姿控制」后可拖动滑块或输入关节角度。点击「场景搭建」可添加和移动障碍物。

运行 `./test.sh` 可检查界面和 13 个场景。无桌面的 Linux 环境使用 `QT_QPA_PLATFORM=offscreen ./test.sh`。完整本地验收使用 `.venv/bin/python tools/windows_acceptance.py`，可选的 `--loopback` 单独测试本机 TCP 和 UDP 接口。

HR705 专用场景支持位姿输入、拖动腕部、逐关节限位、场景搭建和碰撞反馈。CSV 轨迹从「小脑 V3.0 → CSV 轨迹回放」打开，再单独点击「运行 CSV 轨迹」。示例见 [关节轨迹](config/示例关节轨迹.csv)。

[动力学说明](docs/HR705动力学.md) · [EPC 配置](docs/EPC接入.md) · [版本记录](CHANGELOG.md)

## 源码与数据

- `main.py` 是应用入口。`isim/` 包含仿真引擎、界面、运动控制和通信逻辑。
- `config/app.json` 保存场景与网络默认值。发布配置只使用本机回环地址。
- `tests/` 包含本机回归测试。`tools/` 包含模型构建、打包与验收工具。
- `models/samples/` 中的示例附有 [许可证](models/samples/LICENSE) 和 [第三方说明](models/samples/THIRD_PARTY_NOTICES)。

本仓库不含 Python 虚拟环境、离线依赖包、现场配置、运行日志或厂商 SDK 文档。
