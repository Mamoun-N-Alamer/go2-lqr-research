"""Linear discrete Kalman filter, nominal heading and four planted feet."""
import numpy as np
from scipy.linalg import cho_factor, cho_solve

# Assumed noise standard deviations, NOT measurements from hardware.
MEAS_STD = np.repeat([.005, .02, .002, .02], [3, 3, 12, 12])
PROCESS_STD = np.repeat([2e-5, 2e-5, .003, .02], 3)
INITIAL_STD = np.repeat([.02, .05, .2, .5], 3)


def output_matrix(joint_map):
    C = np.zeros((30, 12))
    C[:3, 3:6] = np.eye(3)
    C[3:6, 9:] = np.eye(3)
    C[6:18, :6] = joint_map
    C[18:, 6:] = joint_map
    return C


def observability_rank(A, C):
    rows = [C]
    for _ in range(A.shape[0]-1):
        rows.append(rows[-1] @ A)
    return int(np.linalg.matrix_rank(np.vstack(rows)))


class StandingKalman:
    """Predict using known wrench deviation, correct from sensor-like outputs.

    The initial mean is zero, never the simulator ground truth. A Joseph
    covariance update preserves symmetry/positive semidefiniteness.
    """
    def __init__(self, A, B, C):
        self.A, self.B, self.C = map(np.asarray, (A, B, C))
        n = self.C.shape[0]
        if n not in (6, 30) or self.A.shape != (12, 12) or self.B.shape != (12, 6):
            raise ValueError("expected 12 states, 6 inputs and 6 or 30 measurements")
        self.x = np.zeros(12)
        self.P = np.diag(INITIAL_STD**2)
        self.W = np.diag(PROCESS_STD**2)
        self.V = np.diag(MEAS_STD[:n]**2)
        self.I = np.eye(12)

    def predict(self, u):
        u = np.asarray(u)
        if u.shape != (6,) or not np.all(np.isfinite(u)):
            raise ValueError("invalid wrench")
        self.x = self.A @ self.x + self.B @ u
        self.P = self.A @ self.P @ self.A.T + self.W
        return self.x.copy()

    def correct(self, y):
        y = np.asarray(y)
        if y.shape != (self.C.shape[0],) or not np.all(np.isfinite(y)):
            raise ValueError("invalid measurement")
        PC = self.P @ self.C.T
        L = cho_solve(cho_factor(self.C @ PC + self.V), PC.T).T
        self.x += L @ (y - self.C @ self.x)
        J = self.I - L @ self.C
        self.P = J @ self.P @ J.T + L @ self.V @ L.T
        self.P = (self.P + self.P.T) / 2
        return self.x.copy()
