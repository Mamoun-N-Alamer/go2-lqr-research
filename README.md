# Go2 Research — Foot-relative velocity ablation

**Branch:** `test/foot-relative-velocity`

Test whether horizontal velocity should also be measured relative to the feet.

## What we did

- Compare V3's world-frame velocity feedback with body-minus-feet horizontal velocity.
- Keep the controller gains and other design choices unchanged.
- Test delay boundaries, static and offset payloads, and stronger pushes.

## What we learned

World-frame velocity stood in 9/12 conditions; foot-relative velocity stood in 8/12. The proposed change was not adopted for the frozen V3 comparison. The results do not rule out a more refined estimator.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/foot-relative-velocity
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/relative_velocity_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.relative_velocity_study --output "$RUN"
```

## Further reading

- [Study design](docs/relative_velocity_study.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/4389e8e00793599b6566145e69cb765fa5545c4a/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
