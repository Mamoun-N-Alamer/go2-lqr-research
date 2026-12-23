# Go2 simulation setup (Ubuntu)

Install Git, Python and venv using your package manager. From the cloned project root:

```bash
git clone https://github.com/unitreerobotics/unitree_mujoco.git
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install mujoco pygame scipy matplotlib
python3 -m pip install -e ./unitree_sdk2_python
```

If CycloneDDS installation fails, follow the official [Python SDK instructions](https://github.com/unitreerobotics/unitree_sdk2_python) and set CYCLONEDDS_HOME to the local compatible installation before retrying. An existing valid environment can be reused; do not clone over existing directories.

Edit `unitree_mujoco/simulate_python/config.py` and confirm ROBOT = "go2", DOMAIN_ID = 1, INTERFACE = "lo", and USE_JOYSTICK = 0 if no gamepad is attached.

Terminal 1:
```bash
source .venv/bin/activate
cd unitree_mujoco/simulate_python
python3 unitree_mujoco.py
```

Terminal 2, from the project root:
```bash
source .venv/bin/activate
cd unitree_mujoco/example/python
python3 stand_go2.py
```

This is the upstream simulation demo, not our LQR controller. Run without network-interface arguments. Keep the physical robot disconnected.

Record the exact dependency revisions and installed software versions in the experiment record:
```bash
git -C unitree_mujoco rev-parse HEAD
git -C unitree_sdk2_python rev-parse HEAD
python3 --version
python3 -m pip show mujoco cyclonedds scipy
```

Reference: [Unitree MuJoCo documentation](https://github.com/unitreerobotics/unitree_mujoco). The commands are a starting environment setup; exact versions and a lockfile will be validated once both collaborators reproduce the simulator.
