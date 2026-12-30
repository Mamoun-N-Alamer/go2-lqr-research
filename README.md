# Go2 Research — Integral action — V3+I and body PID

**Branch:** `test/integral-action`

Reduce persistent height and attitude errors caused by unknown constant loads.

## What we did

- Add separately tuned integral action on height, roll and pitch to existing V3 and body PD.
- Choose integral times on development cases, then freeze the settings for 252 official runs.
- Run a separate 176-run stronger-push follow-up.

## What we learned

In eight load cases, the largest V3 height error dropped from 17.1 mm to 0.09 mm. The stronger-push results do not establish a general recovery advantage. V3+I is not LQI: the original Riccati equation was not solved for augmented states.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/integral-action
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/integral_action_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.integral_action_study --choose "$RUN"
python3 -m experiments.integral_action_study --test "$RUN"
```

## Further reading

- [Integral design and protocol](docs/integral_action_plan.md)
- [Archived results and limitations](experiments/results/noor/integral_action/README.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/cdb8a6f543c16fbd2f8001f21ee1073f293e682d/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
