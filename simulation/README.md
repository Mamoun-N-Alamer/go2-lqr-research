# Simulation

## Standalone controller entry points

Stop upstream DDS simulation and keep the physical robot disconnected. These custom controllers use direct MuJoCo Python simulation.

| File | What it does |
| --- | --- |
| [pd_standing.py](pd_standing.py) · [push_test.py](push_test.py) | Joint PD and common push/payload/delay bench. |
| [lqr_standing.py](lqr_standing.py) · [lqr_v2.py](lqr_v2.py) | Body-wrench V1 and contact-aware V2/V3. |
| [integral_action.py](integral_action.py) · [dlqi_standing.py](dlqi_standing.py) | Separate integral and augmented DLQI paths. |
| [standing_observer.py](standing_observer.py) · [kalman_feedback.py](kalman_feedback.py) | Shadow observer and estimated-body feedback integration respectively. |
| [lqr_compare.py](lqr_compare.py) · [lqr_robustness.py](lqr_robustness.py) · [export_response.py](export_response.py) | Comparison, robustness and trace export. |

Use the [main recording guide](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/main/docs/demo_guide.md) to select the proper branch and run each historical demo. For the current experiment, use [the branch README](../README.md).

## Optional SDK2 telemetry (historical foundation)

Custom simulation scripts, read-only state logging, test scenarios and integration adapters. Keep the upstream Unitree checkout separate and use DDS domain 1 / loopback for simulation.

## Milestone 1: verify Go2 telemetry

Start the official Go2 MuJoCo simulator using [setup instructions](../docs/setup.md).
Keep the physical robot disconnected.

Open a second terminal at the project root, activate the virtual environment, and run:

```bash
source .venv/bin/activate
python3 simulation/read_lowstate.py --duration 15 --csv experiments/raw/go2_idle.csv
```

The script is a subscriber only, with DDS domain 1 and interface `lo` fixed in code. No motor commands, network override or vendor motion service are used. It receives the first 12 motor states and IMU quaternion, gyroscope and accelerometer through `rt/lowstate`. Euler angles are derived from the normalized MuJoCo quaternion (w, x, y, z) rather than trusting the SDK's RPY field, which the upstream Python bridge does not populate.

The console should report sustained finite telemetry, an observed receive rate and maximum host receive gap. A failed startup or insufficient capture returns a nonzero status. The host receive timestamp/rate does not represent the simulator clock or prove controller-loop timing or absence of packet loss. The CSV contains the original IMU quaternion, derived Euler angles, gyro, accelerometer, joint positions, velocities and estimated torques. Do not overwrite existing CSV files: choose a new filename for every run.

### Motor order used

FR hip/thigh/calf, FL hip/thigh/calf, RR hip/thigh/calf, RL hip/thigh/calf. This matches the upstream Go2 MuJoCo actuator and sensor order. Units: radians, rad/s, estimated N·m and m/s² for acceleration.

After telemetry is working, repeat capture with a different CSV output path and run the official standing demonstration in a third terminal (without any network-interface argument):

```bash
source .venv/bin/activate
cd unitree_mujoco/example/python
python3 stand_go2.py
```

This upstream demonstration is a PD-based baseline, not a custom LQR. Avoid launching multiple command publishers. Record whether standing and lying down complete, along with the exact dependency commits.

### Local tests (no hardware or simulator required)

```bash
python3 -m unittest discover -s tests -v
```

These tests exercise quaternion conversion, joint extraction, finite-value checks and CSV dimensions. Live DDS integration must still be verified on the collaborators' machines.

References: [Unitree simulation bridge](https://github.com/unitreerobotics/unitree_mujoco/blob/main/simulate_python/unitree_sdk2py_bridge.py), [Go2 model](https://github.com/unitreerobotics/unitree_mujoco/blob/main/unitree_robots/go2/go2.xml), [Unitree SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python).
