# Go2 Research — Joint PD baseline

**Branch:** `feature/pd-standing-baseline`

Create a repeatable reference controller before comparing model-based control.

## What we did

- Implemented joint position/velocity PD with optional nominal gravity feedforward.
- Built MuJoCo standing, push, payload and control-delay tests at a 2 ms simulation step.
- Recorded reference results and explored PD gain tuning.

## What we learned

The baseline is simple and effective for joint tracking. Its disturbance and delay performance depends on the chosen gains; it is not a hardware benchmark.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch feature/pd-standing-baseline
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
python3 -m simulation.push_test --viewer --controller pd+gravity --direction left --force 60 --slow 3
python3 -m simulation.pd_tuning --no-view
```

## Further reading

- [PD reference results](experiments/pd_baseline_results.md)
- [Controller notes](controllers/README.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/09121572f3f533c3f077533ffb6ba03439a33048/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
