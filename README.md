# Go2 Research — V2 — contact-aware standing

**Branch:** `test/lqr-v2`

Prioritize standing over the current feet instead of returning to an absolute horizontal floor position.

## What we did

- Allocate forces only to supporting feet; use joint PD for lifted legs.
- Express horizontal position relative to the center of the feet.
- Compare V1 and V2 with identical baseline gains under several directions and delays.

## What we learned

V2 improved recovery after some strong pushes, especially along the fore–aft axis. The benefit was not universal at higher delays. Earlier push-limit figures depend on the original scene and are not general flat-floor limits. V2 does not plan steps.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch test/lqr-v2
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
python3 -m experiments.lqr_v2 --show forward --force 220 --delay-ms 10
RUN="results/lqr_v2_$(date +%Y%m%d_%H%M%S)"
python3 -m experiments.lqr_v2 --output "$RUN"
```

## Further reading

- [V2 comparison and limitations](experiments/results/noor/lqr_v2.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/904412906316a387076a84c5bff47afd24d5aac2/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
