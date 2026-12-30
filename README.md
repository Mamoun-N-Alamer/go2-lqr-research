# Go2 Research — Standing dynamics model

**Branch:** `feature/standing-model`

Derive the local mathematical model used to design standing controllers.

## What we did

- Extracted mass, center of mass, inertia, foot locations and actuator limits from the Go2 model.
- Derived rigid and planted-feet linear models; compared body-wrench and individual foot-force inputs.
- Analyzed equilibrium, eigenvalues, controllability and observability; provided MATLAB implementation/export.

## What we learned

The planted model captures leg-motion coupling absent from the rigid model. The body-wrench model has 12 states and six inputs; full-state feedback assumes the states are available. MATLAB model validation is not established by the Python tests.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch feature/standing-model
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
python3 -m models.go2_params
python3 -m models.standing_model
python3 -m models.standing_analysis
```

## Further reading

- [Mathematical report](models/standing_model_report.md)
- [MATLAB instructions](matlab/README.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/282cd89dad9ad4293740b7c87de0c96c13d4d572/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
