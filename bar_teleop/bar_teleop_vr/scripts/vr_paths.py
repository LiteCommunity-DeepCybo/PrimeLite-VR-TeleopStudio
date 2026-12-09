"""Default configuration locations shared by graphical and terminal sessions."""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]


def default_hardware_config(root=ROOT):
    """Prefer the operator's port bindings, then this checkout's inventory."""
    bound = root / 'lite_config/can_ports.yaml'
    bundled = root / 'bar_teleop/bar_teleop_vr/bar_teleop_vr_core/config/lite_hardware.yaml'
    return bound if bound.is_file() else bundled
