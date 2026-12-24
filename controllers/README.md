# Controllers

## Joint-PD standing baseline (simulation prototype)

The standalone MuJoCo experiment uses the constant joint reference from the Go2 model's `home` keyframe, starts at that keyframe and applies the independent joint control law with a zero velocity reference:

`tau_requested = Kp * (q_ref - q) - Kd * dq`

Actual commanded torque is clipped to the model's per-actuator control range. Initial gains are 50 N·m/rad and 3.5 N·m·s/rad, inspired by the [official Unitree standing example](https://github.com/unitreerobotics/unitree_mujoco/blob/main/example/python/stand_go2.py); they are starting values, not validated optimal gains. Actuators are indexed by name, not by generalized coordinate ordering. The solver and controller share a fixed 5 ms step by default.

From the repository root with the existing virtual environment activated:

```bash
python3 -m unittest discover -s tests -v
python3 -m simulation.pd_standing --duration 15 --viewer --csv ~/go2-data/pd_baseline_$(date +%Y%m%d_%H%M%S).csv
```

This launches its own MuJoCo simulation; stop the official stand demo and old simulation first. No SDK, DDS, or robot connection is used. The log uses simulation time, not host receive time, and records positions, velocities, reference, requested and saturated motor torques, gains, body height and roll/pitch/yaw before each integration step. A completed run does not by itself establish stability; inspect pose, joint tracking, saturation and contact behavior. No recovery from a fallen pose is implemented. Close the viewer or use Ctrl+C to stop. The script will not overwrite an existing CSV.

The mathematical tests and CLI were verified; a full MuJoCo execution is pending on a machine with the installed model and simulator. Run a baseline experiment before adding repeatable disturbances. Hardware validation is out of scope.
