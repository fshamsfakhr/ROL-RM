# Workspace-local terminal setup; keep the normal user shell configuration.
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi
_rol_rm_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
if [ -f "$_rol_rm_root/install/setup.bash" ]; then
    source "$_rol_rm_root/install/setup.bash"
fi
if [ -f "$HOME/yolo_home/.venv/bin/activate" ]; then
    source "$HOME/yolo_home/.venv/bin/activate"
fi
export PYTHONPATH="$_rol_rm_root/install/isaac_bringup/lib${PYTHONPATH:+:$PYTHONPATH}"
unset _rol_rm_root
