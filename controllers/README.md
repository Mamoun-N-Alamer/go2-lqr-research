# Controllers

## Joint-PD standing baseline (simulation prototype)

The standalone MuJoCo experiment uses the constant joint reference from the Go2 model's `home` keyframe. It starts with those joint angles and the feet just touching the floor (base height 0.28837 m), because the unmodified keyframe places the feet 18 mm below it. It applies the independent joint control law with a zero velocity reference:

`tau_requested = Kp * (q_ref - q) - Kd * dq + tau_ff`

`tau_ff` is zero for plain PD. With `--gravity-compensation` it is the constant torque that holds the starting pose, calculated from the simulator's exact mass. It does not compensate a payload or model error.

Actual commanded torque is clipped to the model's per-actuator control range. The gains are 80 N·m/rad and 2 N·m·s/rad, chosen with `simulation/pd_tuning.py`. The starting values were 50 and 3.5, inspired by the [official Unitree standing example](https://github.com/unitreerobotics/unitree_mujoco/blob/main/example/python/stand_go2.py). Actuators are indexed by name, not by generalized coordinate ordering. The solver and controller share a fixed 2 ms step by default.

From the repository root with the existing virtual environment activated:

```bash
python3 -m unittest discover -s tests -v
python3 -m simulation.pd_standing --duration 15 --viewer --csv ~/go2-data/pd_baseline_$(date +%Y%m%d_%H%M%S).csv
```

This launches its own MuJoCo simulation; stop the official stand demo and old simulation first. No SDK, DDS, or robot connection is used. The log uses simulation time, not host receive time, and records positions, velocities, reference, requested, saturated and feedforward motor torques, gains, body height and roll/pitch/yaw before each integration step. A completed run does not by itself establish stability; inspect pose, joint tracking, saturation and contact behavior. No recovery from a fallen pose is implemented. Close the viewer or use Ctrl+C to stop. The script will not overwrite an existing CSV.

Hardware validation is out of scope.

## Tests of the baseline

| Script | Description |
|---|---|
| `python -m simulation.push_test` | Same pushes for PD and PD + gravity compensation, and the largest push survived. `--viewer` shows one push; `--payload`, `--delay-ms`, `--kp` and `--kd` change the case |
| `python -m simulation.pd_tuning` | Chooses the gains by a stated rule |
| `python -m simulation.pd_baseline` | Records the reference results in `experiments/pd_baseline_results.md`, then shows them |

Set `GO2_SCENE` to the path of `scene.xml` if `unitree_mujoco` is not in this folder.

## Body-wrench LQR prototype

See [prototype guide](../docs/lqr-prototype.md). The body LQR and constrained
force allocator live in `controllers/wrench_lqr.py`; the MuJoCo-only feedback
controller is in `simulation/lqr_standing.py`. The prototype assumes four
planted feet and uses simulator ground-truth state, not hardware measurements.
