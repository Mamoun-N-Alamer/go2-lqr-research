# Models

Derivations, robot parameters, coordinate frames, contact assumptions, equilibrium and state-space models belong here. Record the source of every parameter and validate the model against the simulator.

## Files

| File | Description |
|---|---|
| `go2_params.py` | Reads mass, centre of mass, inertia, foot positions, limits and sensor names from Unitree's `go2.xml` at the corrected standing pose |
| `standing_model.py` | Builds the 12-state linear standing model (A, B, C, D), continuous and discrete, with feet-fixed or rigid legs |
| `standing_analysis.py` | Prints the equilibrium, inertia comparison, eigenvalues, controllability, observability and trial LQR results |
| `export_matlab.py` | Writes the model data used by `matlab/standing_model.m` |
| `standing_model_report.md` | Technical report: assumptions, equations, validation, results and limitations (draft for supervisor review) |

Run the scripts from the repository root, for example `python -m models.standing_analysis`. All values come from the simulator model, not from a physical robot.

## Delay and torque audits

- [delay_audit.py](delay_audit.py): delayed linear state-feedback analysis.
- [delay_damping_audit.py](delay_damping_audit.py): local damping sensitivity.
- [local_torque_delay_audit.py](local_torque_delay_audit.py): torque-path tangent and delay studies.

See [research corrections](../docs/research_corrections.md). Compare linear predictions with nonlinear trial results; a local model is not a hardware delay-margin certificate.
