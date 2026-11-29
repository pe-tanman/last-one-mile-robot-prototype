"""Fetch Unitree's official MuJoCo model of the Go2 (github.com/unitreerobotics/unitree_mujoco) into third_party/.

Only unitree_robots/go2 is checked out (sparse). The model and meshes are Unitree's, BSD-3-Clause
(third_party/unitree_mujoco/LICENSE). The same repo has the SDK2 bridge (simulate_python/) that lets code
written for the real Go2's low-level interface drive this simulation.   Run once:  python3 fetch_go2.py
"""
import os, subprocess

REPO = "https://github.com/unitreerobotics/unitree_mujoco.git"
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "third_party", "unitree_mujoco")
GO2_DIR = os.path.join(ROOT, "unitree_robots", "go2")


def fetch():
    if os.path.exists(os.path.join(GO2_DIR, "go2.xml")):
        return GO2_DIR
    os.makedirs(os.path.dirname(ROOT), exist_ok=True)
    subprocess.run(["git", "clone", "--depth", "1", "--filter=blob:none", "--sparse", REPO, ROOT], check=True)
    subprocess.run(["git", "-C", ROOT, "sparse-checkout", "set", "unitree_robots/go2", "simulate_python"], check=True)
    return GO2_DIR


if __name__ == "__main__":
    print("Go2 model in", fetch())
