"""Use the same isolated launcher as the operator. Each run starts a fresh world."""
from pathlib import Path
import subprocess


def test_pick_and_place():
    root = Path(__file__).resolve().parents[3]
    run = subprocess.run(['bash', 'scripts/workcell.sh', '--headless'],
                         cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(run.stdout)
    assert run.returncode == 0, run.stdout
    assert 'PASS bench collision detected' in run.stdout
    assert 'PASS autonomous pick and place' in run.stdout
