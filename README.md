# Go2 Research — Matched DLQR tuning

**Branch:** `test/matched-dlqr-tuning`

Give DLQR a comparable candidate-search budget to independently tuned body PD.

## What we did

- Predeclare six DLQR weight choices and use the same seven development cases.
- Freeze the winning candidate before new validation.
- Compare it with frozen V3 and independent body PD over 12 fresh cases.

## What we learned

The selected DLQR stood in 8/12, V3 in 9/12 and independent body PD in 10/12. Equal candidate counts do not establish equal optimal tuning or statistical reliability.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/matched-dlqr-tuning
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
RUN="results/matched_dlqr_$(date +%Y%m%d_%H%M%S)"
mkdir -p results
python3 -m experiments.matched_dlqr_study --output "$RUN"
```

## Further reading

- [Design and protocol](docs/matched_dlqr_study.md)
- [Results and handoff](docs/noor_handoff_2026-12-29.md)
- [Viewer instructions](docs/matched_dlqr_viewer.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/ad4bd4dcf0d2e79e0d39486cf576511122fd20c1/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
