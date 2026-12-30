# Collaboration workflow

Human project contributors: Mamoun Al Amer ([GitHub](https://github.com/Mamoun-N-Alamer)) and Noor Habash ([GitHub](https://github.com/nhabash4)).

## Inspect or update existing work

```bash
git status
git fetch origin
git branch -a
git switch --detach origin/feature/lqr-standing-prototype
```

A detached checkout is for inspection and reproduction only; do not make development commits there. Commit or stash local changes before switching.

## Develop on a branch

Start from the branch that actually contains the work you need. Check the [branch guide](docs/branch_guide.md). Use `main` for shared setup/docs; select the appropriate controller or experiment branch for research changes. Coordinate the reviewed base branch with the other collaborator.

```bash
git fetch origin
git switch -c feature/contact-aware-lqr origin/feature/lqr-standing-prototype

# After completing and reviewing changes:
python3 -m unittest discover -s tests -v
git status
git add <specific-files>
git commit -m "Describe the focused change"
git push -u origin HEAD
```

Open a pull request into the agreed target branch (LQR fixes into the LQR integration branch, independent foundation changes into main). Both collaborators should review control changes and test results before merging. Preserve the original PD and model reference results for comparisons.

Use `git pull --ff-only` to update a tracking branch when the working tree is clean. If it reports divergence, stop and coordinate; do not force-push, reset shared branches, or rewrite someone else's commits without explicit agreement. Existing commits and their attribution remain unchanged.

## Results and recordings

Generated root `results/` and `experiments/raw/` are local outputs. Follow the [results and reproducibility guide](docs/results_guide.md) for a reviewed archive under `experiments/results/`, with summary data, protocol, provenance and approved figures. Never stage large raw archives, private recordings or third-party checkouts. For viewers use the [recording guide](docs/demo_guide.md).

## Research and attribution

- Set your own Git user name and email; commit under your own identity.
- Add co-author trailers only with both team members' agreement. Document significant external assistance as required by the institution.
- Review generated code and independently verify claims and results. Document SI units, frames, sample time, assumptions, dependency versions and experimental conditions.
- Include tests or a reproducible experiment with controller changes. Report negative results and limitations, not only successful trials.
- Do not commit credentials, large raw logs, private recordings, vendor checkouts or unapproved research data. Do not publish results before supervisor approval.

All development is simulation-only until an explicit, reviewed hardware commissioning plan is approved. Never send experimental joint commands to a physical robot by default.
