# Go2 Research — V1 — body-wrench DLQR

**Branch:** `feature/lqr-standing-prototype`

Integrate the standing model and PD test bench into the first closed-loop body controller.

## What we did

- Designed discrete LQR for the 12-state planted model.
- Converted the target body wrench into foot forces subject to friction and motor limits.
- Compared joint PD + gravity and LQR under pushes, delays and unknown payloads.

## What we learned

In a nominal 60 N lateral push with 10 ms delay, peak relative tilt was about 0.44° with LQR versus 2.82° with the original PD. The original LQR nevertheless sagged about 33 mm under a centered unknown 5 kg payload. These are case-specific results with ideal state feedback, not general superiority.

## Run this branch

For a fresh installation, follow the [shared Ubuntu setup](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#1-clone-and-set-up-ubuntu). For an existing clone, save or stash any uncommitted changes before switching branches.

```bash
cd ~/go2-lqr-research
git status
git fetch origin
git switch feature/lqr-standing-prototype
git pull --ff-only
source .venv/bin/activate
python3 -m unittest discover -s tests -v
python3 -m simulation.lqr_standing --viewer --force 60 --direction left --delay-ms 10 --slow 3
python3 -m simulation.lqr_compare
python3 -m simulation.lqr_robustness
```

## Further reading

- [Controller design](docs/lqr-prototype.md)
- [Robustness results](experiments/lqr_robustness_results.md)
- [Previous detailed README (historical reference)](https://github.com/Mamoun-N-Alamer/go2-lqr-research/blob/948d3aee2a1ceccd42b0b22410ea64c8842124e8/README.md)
- [All research branches](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/main#research-branches)

**Scope:** MuJoCo simulation research only. No physical robot deployment or hardware safety approval.
