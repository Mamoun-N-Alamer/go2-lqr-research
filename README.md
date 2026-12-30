# Go2 Research — V3 — vertical-wrench tuning

**Branch:** `test/lqr-v2-tuned`

Reduce V2 height sag without unnecessarily changing the remaining input weights.

## What we did

- Compared original, all-force-tuned and vertical-only-tuned variants against joint PD.
- Selected V3's vertical-only tuning and froze the candidate before the harder screen.
- Built a 26-condition held-out robustness screen covering load, delay, force and friction.

## What we learned

V3 met the standing criterion in 16/16 development conditions but only 13/26 held-out conditions. Height improvement is meaningful; threshold-based pass counts do not establish general robustness.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/lqr-v2-tuned
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
mkdir -p results
python3 -m experiments.lqr_v2_axis_study --csv "results/lqr_v2_axis_$(date +%Y%m%d_%H%M%S).csv"
python3 -m experiments.lqr_v3_validation --csv "results/lqr_v3_validation_$(date +%Y%m%d_%H%M%S).csv"
```

## Further reading

- [Gain study](experiments/lqr_v2_gain_study.md)
- [Axis study](experiments/lqr_v2_axis_study.md)
- [Held-out protocol](experiments/lqr_v3_validation.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/848f68af994876c5fbbb8cb2b02b8dc610e8d514/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
