"""Preview a local USD stage using Isaac Sim's graphical application."""
import argparse
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("scene", nargs="?", default=str(Path(__file__).resolve().parents[2] / "f1-1205_locomotion_scene/isaac/scene_with_visual.usda"))
args = parser.parse_args()
scene = Path(args.scene).expanduser().resolve(strict=True)

from isaacsim import SimulationApp
app = SimulationApp({"headless": False})
try:
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view

    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError(f"Could not open stage: {scene}")
    set_camera_view(eye=[-33.0, 14.0, 2.5], target=[-28.85288, 17.43443, -1.42954])
    print(f"Loaded scene: {scene}", flush=True)
    while app.is_running():
        app.update()
finally:
    app.close()
