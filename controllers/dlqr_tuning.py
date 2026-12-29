"""Fixed-budget DLQR weight search and protocol checks (simulation only)."""
from dataclasses import dataclass

import numpy as np

from controllers.body_pd_poles import development_score
from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr


@dataclass(frozen=True)
class WeightProfile:
    name: str
    wrench_scale_factor: float
    velocity_cost_factor: float


# Fixed before inspecting new simulation outcomes. Start around V3 rather
# than the original LQR, preserving its vertical-only force-scale factor.
PROFILES = tuple(
    WeightProfile(f"dlqr_w{w:.2f}_v{v:.1f}", w, v)
    for w in (.75, 1., 1.5) for v in (.5, 2.)
)


def riccati_scales(wrench_scale_factor, velocity_cost_factor):
    """Return state and wrench scales, not the diagonal Q and R entries.

    Relative to V3: Q_v *= velocity_cost_factor and
    R /= wrench_scale_factor**2 for all six wrench channels.
    Pose costs remain unchanged. The allocator's weights are not modified.
    """
    factors = np.array([wrench_scale_factor, velocity_cost_factor], dtype=float)
    if not np.all(np.isfinite(factors)) or np.any(factors <= 0):
        raise ValueError("weight factors must be positive and finite")
    q, r = STATE_SCALE.copy(), WRENCH_SCALE.copy()
    r[2] *= 4.  # Frozen V3 vertical scale; this is NOT a QP change.
    q[6:] /= np.sqrt(velocity_cost_factor)
    r *= wrench_scale_factor
    return q, r


def candidate_gains(A, B):
    """Compute six full Riccati gains on the same nominal discrete plant."""
    A, B = np.asarray(A, dtype=float), np.asarray(B, dtype=float)
    if (A.shape != (12, 12) or B.shape != (12, 6)
            or not all(np.isfinite(v).all() for v in (A, B))):
        raise ValueError("expected finite nominal 12-state, 6-wrench model")
    matrices, radii, weights = {}, {}, {}
    for p in PROFILES:
        q, r = riccati_scales(p.wrench_scale_factor, p.velocity_cost_factor)
        K = discrete_lqr(A, B, q, r)
        rho = float(np.max(np.abs(np.linalg.eigvals(A - B @ K))))
        if not np.isfinite(K).all() or not np.isfinite(rho) or rho >= 1.:
            # Abort rather than silently shrink the six-candidate budget.
            raise ValueError(f"{p.name}: nominal discrete gain is not Schur stable")
        matrices[p.name], radii[p.name] = K, rho
        weights[p.name] = dict(q_scale=q.tolist(), r_scale=r.tolist(),
                               Q_diagonal=(q**-2).tolist(), R_diagonal=(r**-2).tolist())
    return matrices, radii, weights


def select_candidate(rows, case_names):
    """Require exactly one protocol-valid result for every candidate/case.

    Use precisely the same ranking as the independent body-PD study.
    Stable ordering gives the declared profile order as the final tie break.
    No validation rows may be passed to this function.
    """
    labels = tuple(p.name for p in PROFILES)
    names = tuple(case_names)
    if not names or len(set(names)) != len(names):
        raise ValueError("development cases must be unique and nonempty")
    expected = {(case, label) for case in names for label in labels}
    got = [(r.get("name"), r.get("controller")) for r in rows]
    if len(got) != len(expected) or set(got) != expected:
        raise ValueError("development matrix is incomplete or contains duplicates")
    if any(r.get("stage") != "dev" or not r.get("protocol_valid") for r in rows):
        raise ValueError("invalid development protocol; no candidate selected")
    scores = {label: development_score([r for r in rows if r["controller"] == label])
              for label in labels}
    return min(labels, key=scores.get), scores


def matched_metrics(rows, winner, reference):
    """Descriptive means over the same valid, standing, complete paired cases."""
    pairs = {}
    for row in rows:
        pairs.setdefault(row["name"], {})[row["controller"]] = row
    fields = ("peak_deg", "final_height_error_mm", "final_pitch_deg", "rms_torque_Nm")
    comparable = []
    for pair in pairs.values():
        a, b = pair.get(winner), pair.get(reference)
        if a is None or b is None:
            continue
        if all(r.get("protocol_valid") and r.get("standing_again")
               and r.get("completed") and all(
                    r.get(k) is not None and np.isfinite(r[k]) for k in fields)
               for r in (a, b)):
            comparable.append((a, b))
    metrics = {"matched_standing_complete_cases": len(comparable),
               "cases": [a["name"] for a, _ in comparable], "means": {}}
    if comparable:
        for i, label in enumerate((winner, reference)):
            metrics["means"][label] = {
                field: float(np.mean([abs(pair[i][field]) for pair in comparable]))
                for field in fields}
    return metrics

