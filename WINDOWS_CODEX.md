# Windows 部署

使用 64 位 CPython 3.12，在项目根目录打开 PowerShell。先创建虚拟环境，按锁定的版本和哈希安装适用于 Windows 的依赖。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --only-binary=:all: --require-hashes -r windows\requirements-win312.lock
.\.venv\Scripts\python.exe -m pip check
.\run.cmd
```

若使用离线安装，需预先将与锁文件匹配的所有 wheel 放入 `windows\wheels`，再运行 `setup_windows.cmd`。此仓库仅包含依赖清单。不要从 Linux 复制虚拟环境。

启动后打开「差速小车」，点击「单步」确认仿真时间增加，点击「截图」检查输出目录。HR705 全套回归测试需要配套模型资源。联机调试前请阅读 [EPC 配置](docs/EPC接入.md)。
