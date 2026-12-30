# Go2 Research — Matched DLQR failure diagnostics

**Branch:** `test/noor-matched-dlqr-diagnostics`

Understand why controllers recover or fail in specific difficult cases.

## What we did

- Record nine detailed traces across three chosen conditions and three frozen controllers.
- Inspect contact loss, saturation, body tilt, support geometry and force allocation.
- Use nearby-condition sensitivity tests and MATLAB plots to investigate suspected failure mechanisms.

## What we learned

The cases were selected after reviewing earlier results. They are useful for diagnosis, not a new independent performance benchmark; no gain changes are justified solely by these traces.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/noor-matched-dlqr-diagnostics
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/matched_dlqr_diagnostics_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.matched_dlqr_failure_study --output "$RUN"
python3 -m experiments.matched_dlqr_failure_study --nearby "$RUN/nearby.csv"
```

## Further reading

- [Archived diagnostics](experiments/results/noor/matched_dlqr_diagnostics/README.md)
- [MATLAB plotting instructions](matlab/README.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/c7610957590822d2023e9c019a8dc05ae0704f4d/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
