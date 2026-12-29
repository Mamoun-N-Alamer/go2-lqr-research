"""Capture force allocation failures without changing controller behavior."""
import json
from pathlib import Path

import numpy as np


class ForcePlanError(RuntimeError):
    """A solver stop, not an infeasibility certificate."""
    def __init__(self, message, *, H, b, C, limit, x0, candidate, **context):
        super().__init__(message)
        self.arrays = {k: np.array(v, copy=True) for k, v in
                       dict(H=H, b=b, C=C, limit=limit, x0=x0,
                            candidate=candidate, **context).items()}

    def save(self, path, **metadata):
        """Portable, non-pickle NPZ; never overwrite an earlier capture."""
        with Path(path).open("xb") as f:
            np.savez_compressed(f, **self.arrays,
                                metadata_json=np.array(json.dumps({"error": str(self), **metadata})))
