# Tests

On `main`, tests cover the shared read-only telemetry foundation. The [current experiment branch](https://github.com/Mamoun-N-Alamer/go2-lqr-research/tree/test/kalman-feedback/tests) also includes standing dynamics, PD, DLQR, integral action, Kalman feedback, numerical constraints and plotting checks.

From your chosen branch and activated virtual environment:

```bash
python3 -m unittest discover -s tests -v
```

Passing unit and simulator regression tests does not establish hardware readiness or general robustness. See [setup](../docs/setup.md) and the [branch guide](../docs/branch_guide.md).
