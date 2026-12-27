# Go2 simulation setup (Ubuntu)

## 1. Fresh clone and standalone environment

Install Git, Python and venv with the Ubuntu package manager if needed.

```bash
cd ~
git clone https://github.com/Mamoun-N-Alamer/go2-lqr-research.git
cd go2-lqr-research
git clone https://github.com/unitreerobotics/unitree_mujoco.git
git -C unitree_mujoco switch --detach 1eb6642

python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install mujoco==3.17.0 numpy==2.2.6 scipy==1.15.3 matplotlib==3.10.9
```

These package versions and the model revision are from the original standing-model reproduction environment. Later headless LQR tests also passed with Python 3.12, MuJoCo 3.17.0, NumPy 2.5.5 and SciPy 1.17.0. This is not a complete system-wide lockfile. Keep an existing working checkout and virtual environment, and record their actual versions; do not clone over existing directories or move a virtual environment.

The standalone PD, standing-model and LQR scripts use MuJoCo directly. They do not require SDK2/DDS. The model branch and LQR integration expect `unitree_mujoco/unitree_robots/go2/go2.xml` inside the repository. `GO2_SCENE` can override the scene used by the PD and LQR bench but not the standing-model XML.

## 2. Switch branches and verify

From the project directory:

```bash
git status
git fetch origin
git branch -a
source .venv/bin/activate
git switch --detach origin/feature/lqr-standing-prototype
python3 -m unittest discover -s tests -v
```

See the [repository README](../README.md) for each branch's run commands. Use the branch that contains the module being run. Stop old viewers or SDK simulation processes before launching another experiment.

## 3. Optional SDK2 / DDS simulation telemetry

Only required for the upstream demo and read-only SDK telemetry on `main`. Keep the physical robot disconnected.

```bash
git switch main
git pull --ff-only
source .venv/bin/activate
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
python3 -m pip install pygame
python3 -m pip install -e ./unitree_sdk2_python
```

If the SDK checkout already exists, reuse it rather than cloning again. If CycloneDDS installation fails, follow the official [Python SDK instructions](https://github.com/unitreerobotics/unitree_sdk2_python) and set CYCLONEDDS_HOME to the local compatible installation if required.

Edit `unitree_mujoco/simulate_python/config.py` and confirm `ROBOT = "go2"`, `DOMAIN_ID = 1`, `INTERFACE = "lo"` and `USE_JOYSTICK = 0` if no gamepad is attached.

Terminal 1 — upstream simulator, from project root:

```bash
source .venv/bin/activate
cd unitree_mujoco/simulate_python
python3 unitree_mujoco.py
```

Terminal 2 — read-only telemetry, from project root:

```bash
source .venv/bin/activate
python3 simulation/read_lowstate.py --duration 15 --csv "experiments/raw/go2_idle_$(date +%Y%m%d_%H%M%S).csv"
```

Terminal 3 — optional upstream standing demo, from project root:

```bash
source .venv/bin/activate
cd unitree_mujoco/example/python
python3 stand_go2.py
```

This is Unitree's upstream demo, not the custom LQR. Use loopback only, without network-interface arguments, and avoid multiple command publishers. See [telemetry documentation](../simulation/README.md). For the standalone controllers, stop the upstream demo and use the branch-specific commands in the README instead.

## 4. Record the environment before each research experiment

```bash
git branch --show-current
git rev-parse HEAD
git -C unitree_mujoco rev-parse HEAD
# Optional: if installed
git -C unitree_sdk2_python rev-parse HEAD
python3 --version
python3 -m pip show mujoco numpy scipy matplotlib cyclonedds
```

Write the actual dependency versions, initial pose, sample time, disturbance, payload, delay and controller settings alongside the experiment summary. Keep raw logs and vendor checkouts outside Git commits.

References: [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco), [Unitree SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python).
