# Go2 Research — Independent body PD design

**Branch:** `test/independent-body-pd`

Compare LQR against a body PD controller designed independently, rather than only matching LQR's diagonal gains.

## What we did

- Use discrete pole placement to choose body PD gains.
- Screen six candidates on seven development cases.
- Evaluate frozen controllers on a separate 12-case validation set.

## What we learned

Independent body PD stood in 12/12 and frozen V3 in 10/12 on that validation set. The tuning opportunities differed, so this is not a universal ranking.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/independent-body-pd
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/independent_body_pd_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.body_pd_pole_study --output "$RUN"
```

## Further reading

- [Design and protocol](docs/body_pd_pole_study.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/b7abefcb9548b7623e5a7a8217b8cc1e8541d386/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
