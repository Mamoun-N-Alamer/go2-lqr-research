# Collaboration workflow

Human project contributors: Mamoun Al Amer ([GitHub](https://github.com/Mamoun-N-Alamer)) and Noor ([GitHub](https://github.com/nhabash4)). See [AI assistance and research accountability](docs/ai-assistance.md) for tool-use disclosure.

## Inspect or update existing work

```bash
git status
git fetch origin
git branch -a
git switch --detach origin/feature/lqr-standing-prototype
```

A detached checkout is for inspection and reproduction only; do not make development commits there. Commit or stash local changes before switching.

## Develop on a branch

Start from the branch that actually contains the work you need. For LQR improvements, use the integration branch. For independent shared foundation changes, use `main`.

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

## Research and attribution

- Set your own Git user name and email; commit under your own identity.
- Do not add automated AI co-author trailers to new commits unless both team members agree. Document AI assistance separately, in accordance with institutional requirements; disclose substantial AI use accurately.
- Review generated code and independently verify claims and results. Document SI units, frames, sample time, assumptions, dependency versions and experimental conditions.
- Include tests or a reproducible experiment with controller changes. Report negative results and limitations, not only successful trials.
- Do not commit credentials, large raw logs, private recordings, vendor checkouts or unapproved research data. Do not publish results before supervisor approval.

All development is simulation-only until an explicit, reviewed hardware commissioning plan is approved. Never send experimental joint commands to a physical robot by default.
