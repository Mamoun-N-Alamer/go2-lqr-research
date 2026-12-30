# Go2 Research — Experiments 5–8 — robustness and tuning

**Branch:** `feature/noor-experiments`

Extend the original benchmark with Noor's control-effort and robustness studies.

## What we did

- 5: compare control effort from paired benchmark trials.
- 6: search for the largest pushes followed by standing recovery.
- 7: explore PD and LQR gain choices; 8: visualize robustness across payload, direction and delay.
- Save reports, CSVs and figures; include delay-limit and after-tuning screens.

## What we learned

Peak tilt, recovery, control effort and survival measure different things. The push limits are exploratory results in the original scene, not certified limits on a real robot or unobstructed floor.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch feature/noor-experiments
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/noor_experiments_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.control_effort --no-view --output "$RUN"
python3 -m experiments.robustness_heatmap --no-view --output "$RUN"
python3 -m experiments.push_limit --no-view --output "$RUN"
python3 -m experiments.gain_tuning --no-view --output "$RUN"
```

## Further reading

- [Experiment index and archived results](experiments/README.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/d1210d7730f269d850ef80e5caf96f76606ea658/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
