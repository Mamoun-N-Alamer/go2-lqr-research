# MATLAB and Simulink

State-space analysis, continuous/discrete LQR design, model verification and plotting scripts. Record toolbox versions and any model assumptions.

`standing_model.m` mirrors `models/standing_model.py` and is **untested** (no MATLAB was available). Its data file, `standing_model_data.json`, is written by `python -m models.export_matlab`.

## Files

| File | Description |
|---|---|
| `standing_model.m` | Function returning the standing model matrices; compares its A and B with the Python ones |
| `standing_model_data.json` | Generated model data and reference matrices; do not edit by hand |
| `matched_dlqr_failure_plots.m` | Figures of the matched DLQR failure study from its trace files; the same as the Python ones |
