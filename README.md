# Go2 Research — Matched body PD ablation

**Branch:** `test/body-pd-ablation`

Separate the benefit of body-wrench control from the benefit of the full LQR gain matrix.

## What we did

- Construct a diagonal body PD feedback law using matched diagonal gains.
- Use the same V3 contact-aware force-allocation architecture.
- Compare original/tuned joint PD, matched body PD and V3 across the same 12 cases.

## What we learned

Standing counts were 4/12 and 5/12 for the two joint PD variants, and 9/12 for each body PD and V3. This suggests the body-control architecture matters; the screen does not isolate universal superiority of LQR.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/body-pd-ablation
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/body_pd_ablation_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.body_pd_study --output "$RUN"
```

## Further reading

- [Ablation protocol](docs/body_pd_study.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/867300e27fe8798258a3f7e491ea576d6a98dfb7/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
