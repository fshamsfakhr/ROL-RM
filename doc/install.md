# Installation

The FR3 example uses Ubuntu 24.04, [ROS 2 Jazzy Desktop](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), an NVIDIA RTX GPU and [Isaac Sim 6.1 standalone](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/download.html). Install Isaac Sim in `~/isaacsim` or set `ISAAC_SIM_PATH` to the directory containing `python.sh`. The first launch needs internet access for NVIDIA assets.

For [2D tracking on an RGB topic](../src/rgb_tracking/README.md), skip Isaac Sim and the scene assets. Prefix the clone command with `GIT_LFS_SKIP_SMUDGE=1` and pass only `src/rgb_tracking` to `rosdep install`.

## Get the workspace

Install Git LFS before cloning so Git fetches the models and bracket. In an existing checkout, run `git lfs pull` instead of cloning again.

```bash
sudo apt update
sudo apt install git git-lfs curl ros-dev-tools python3-venv
git lfs install
git clone https://github.com/fshamsfakhr/ROL-RM.git
cd ROL-RM
source /opt/ros/jazzy/setup.bash
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src/isaac_bringup src/rgb_tracking --ignore-src -y
```

## Install YOLOE

The tracker uses the system Python with access to ROS packages. These are the versions used in the FR3 demo. Isaac Sim runs in its own Python environment.

```bash
/usr/bin/python3 -m venv --system-site-packages ~/yolo_home/.venv
py=~/yolo_home/.venv/bin/python
"$py" -m pip install torch==2.8.0 torchvision==0.23.0 --index-url https://download.pytorch.org/whl/cu128
"$py" -m pip install ultralytics==8.4.203 numpy==1.26.4 opencv-python==4.11.0.86
"$py" -m pip install git+https://github.com/ultralytics/CLIP.git@90b7aac257b617c8fe7c17bffe4196b8bc9fd26a
```

Keep the detector and its MobileCLIP text encoder together. The launcher uses these paths by default.

```bash
mkdir -p ~/yolo_home/checkpoints
for model in yoloe-26s-seg.pt mobileclip2_b.ts; do
  curl -fL "https://github.com/ultralytics/assets/releases/download/v8.4.0/$model" \
    -o "$HOME/yolo_home/checkpoints/$model"
done
```

Continue with [build, launch and pickup](../README.md#run-the-fr3-example) or [track a camera topic](../src/rgb_tracking/README.md#run-on-your-own-camera). For a different interpreter or weights directory, see [launch options](../src/isaac_bringup/README.md#launch-options) and [tracker settings](../src/rgb_tracking/config/tracking.yaml).
