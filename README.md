# Go2 Research — Experiments 1–4 — MATLAB results

**Branch:** `feature/research-experiments`

Make the original PD and LQR comparisons reproducible and presentation-ready.

## What we did

- 1: control-delay sensitivity; 2: recovery time.
- 3: roll and pitch time responses; 4: centered and rear unknown-payload tracking.
- Added time-series export and MATLAB plotting scripts with PDF, PNG and FIG output.

## What we learned

The original LQR reduced relative tilt in the tested nominal pushes, but unknown mass caused a persistent height error. A reported zero recovery time means the tilt never exceeded the threshold, not instantaneous settling.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch feature/research-experiments
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
if [ ! -f results/robustness_full.csv ]; then
    python3 -m simulation.lqr_robustness --full --csv results/robustness_full.csv
fi
if [ ! -d results/go2_response/traces ] || [ -z "$(ls -A results/go2_response/traces)" ]; then
    python3 -m simulation.export_response --output results/go2_response/traces
fi
```

In MATLAB (after generating the files):

```matlab
cd('~/go2-lqr-research');
addpath('matlab');
research_experiments(1:4);
```
Move incomplete generated files aside before rerunning.

## Further reading

- [Experiment report and MATLAB instructions](experiments/research_handoff.md)
- [Archived benchmark CSV](experiments/results/mamoun/robustness_full.csv)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/d9e198094c204b30d760e8edfa129826f815ef35/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
