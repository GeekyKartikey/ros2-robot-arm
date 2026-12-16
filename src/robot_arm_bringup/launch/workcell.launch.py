"""Isolated, full-mass simulation and a planning-only MoveIt group."""
from pathlib import Path
import runpy


def generate_launch_description():
    common = Path(__file__).with_name('reference_arm_sim.launch.py')
    return runpy.run_path(str(common))['arm_launch'](workcell=True)
