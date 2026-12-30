# Go2 Research — Research diagnostics and corrections

**Branch:** `test/research-corrections`

Investigate failures and improve experimental interpretation without silently replacing the baseline.

## What we did

- Added friction/contact checks, failure classification and optimizer diagnostics.
- Compared stance-motor torque constraints and replayed force-allocation problems offline.
- Studied delayed linear dynamics, local torque tangent models, damping and disturbance-amplitude effects.

## What we learned

Numerical solver stops, contact changes, actuator saturation and falls must be reported separately. Linear delay predictions and nonlinear outcomes are different evidence; the diagnostics do not certify a hardware delay margin.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/research-corrections
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/research_diagnostics_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.research_diagnostics --stance-bounds-comparison --output "$RUN"
python3 -m models.delay_damping_audit --output "${RUN}_damping"
```

## Further reading

- [Correction protocol and remaining caveats](docs/research_corrections.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/ed60e42927a516949b233e01b83df01d313622b5/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
