# Collaboration workflow

1. Update main: `git switch main && git pull --ff-only`.
2. Create a descriptive feature branch, e.g. `git switch -c feature/joint-state-logging`.
3. Make focused commits and push: `git push -u origin HEAD`.
4. Open a pull request against main. Both collaborators should review control changes and test results before merging.

Document units (SI), coordinate-frame conventions, sampling time, model assumptions and dependency versions. Include tests or a reproducible experiment with each controller change.

Do not commit credentials, large raw logs, private recordings, vendor code checkouts or unapproved research data. Do not publish results before supervisor approval.

All development is simulation-only until an explicit, reviewed hardware commissioning plan is approved. Never send experimental joint commands to a physical robot by default.
