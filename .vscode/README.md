# VS Code setup

Open the repository root and install the [recommended extensions](extensions.json).
Build the [ROS 2 workspace](../README.md#run-the-fr3-example) and select the YOLOE
virtual environment as the Python interpreter.

- **Project ROS 2 + YOLO** sources Jazzy and the local overlay in a new terminal.
- **Python: Current ROS/YOLO script** runs the active Python file in the detector environment.
- **Python: Attach to Isaac Sim** connects to a running debugpy listener on port 5678.

Use the [standalone tracker](../src/rgb_tracking/README.md) for a camera-only
setup. For simulator development, run **Refresh ROS and Isaac editor paths**
after building or moving the workspace. The equivalent terminal command is

```bash
python3 .vscode/configure.py --isaac ~/isaacsim --python ~/yolo_home/.venv/bin/python
```

This refreshes local `ros.env`, `settings.json` and the ignored `.isaac-python`
index. Isaac modules run through the [simulator launcher](../src/isaac_bringup/README.md).
Edit Python modules in [isaac_bringup/src](../src/isaac_bringup/src/) and
[rgb_tracking/src](../src/rgb_tracking/src/). The editor index is for code completion only.
