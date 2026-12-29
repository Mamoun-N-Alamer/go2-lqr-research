"""Offline investigation of captured force QPs. No controller or hardware commands."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import LinearConstraint, linprog, minimize
from scipy.sparse import csc_matrix


def inspect_qp(H, b, C, limit, x0, candidate, try_osqp=False):
    """Distinguish numerical stop from feasibility; independently check residuals."""
    H, b, C, limit, x0, candidate = map(np.asarray, (H, b, C, limit, x0, candidate))
    n = len(b)
    if H.shape != (n, n) or C.shape != (len(limit), n):
        raise ValueError("invalid QP dimensions")
    def violation(x):
        return None if x is None or not np.all(np.isfinite(x)) else float(max(0., np.max(C @ x - limit)))
    def objective(x):
        return None if x is None or not np.all(np.isfinite(x)) else float(.5*x@H@x-b@x)
    info = dict(dim=n, hessian_min_eigenvalue=float(np.min(np.linalg.eigvalsh((H+H.T)/2))),
                initial_violation=violation(x0), returned_violation=violation(candidate),
                returned_objective=objective(candidate))
    # No nonnegative default bounds: horizontal foot forces may go either way.
    lp = linprog(np.zeros(n), A_ub=C, b_ub=limit, bounds=[(None, None)] * n,
                 method="highs")
    info.update(feasibility_status=int(lp.status), feasibility_message=str(lp.message),
                feasible_point_violation=violation(lp.x))
    if lp.success and violation(lp.x) <= 1e-6:
        result = minimize(lambda x: .5*x@H@x-b@x, lp.x, jac=lambda x: H@x-b,
                          method="SLSQP", constraints=[LinearConstraint(C, -np.inf, limit)],
                          options={"ftol": 1e-10, "maxiter": 250})
        info.update(feasible_start_slsqp_status=int(result.status),
                    feasible_start_slsqp_message=str(result.message),
                    feasible_start_slsqp_violation=violation(result.x),
                    feasible_start_slsqp_objective=objective(result.x))
    if try_osqp:
        try:
            import osqp
        except ImportError:
            info["osqp_status"] = "not installed"
            return info
        solver = osqp.OSQP()
        solver.setup(P=csc_matrix((H+H.T)/2), q=-b, A=csc_matrix(C),
                     l=np.full(len(limit), -np.inf), u=limit, verbose=False,
                     eps_abs=1e-8, eps_rel=1e-8, max_iter=20000, polishing=True)
        if lp.success:
            solver.warm_start(x=lp.x)
        result = solver.solve()
        solved = result.info.status_val in (1, 2)
        info.update(osqp_version=osqp.__version__, osqp_status=str(result.info.status),
                    osqp_status_value=int(result.info.status_val),
                    osqp_iterations=int(result.info.iter),
                    osqp_violation=violation(result.x) if solved else None,
                    osqp_objective=objective(result.x) if solved else None)
    return info


def replay(path, try_osqp=False):
    with np.load(path, allow_pickle=False) as data:
        metadata = json.loads(str(data["metadata_json"]))
        info = inspect_qp(*(data[k] for k in ("H", "b", "C", "limit", "x0", "candidate")),
                          try_osqp=try_osqp)
    return {"capture": str(path), **metadata, **info}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="one capture or a diagnostic run directory")
    parser.add_argument("--osqp", action="store_true", help="also evaluate optional OSQP offline")
    parser.add_argument("--json", type=Path, required=True, help="new output; never overwrites")
    args = parser.parse_args()
    if args.json.exists():
        parser.error("choose a new output file")
    paths = sorted(args.path.rglob("qp_failure.npz")) if args.path.is_dir() else [args.path]
    if not paths:
        print("No captured QP failures found; no solver comparison can be made.")
    rows = [replay(path, args.osqp) for path in paths]
    args.json.parent.mkdir(parents=True, exist_ok=True)
    with args.json.open("x", encoding="utf-8") as f:
        json.dump(rows, f, indent=2, allow_nan=False)
    for row in rows:
        print(json.dumps(row, indent=2, allow_nan=False))
    print("A feasible LP point with checked residual disproves 'no solution'.")
    print("Solver status alone does not prove robust real-time behavior. No solver was replaced.")


if __name__ == "__main__":
    main()
