"""Synthetic plotting fixtures, not research evidence."""
import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from experiments import plot_kalman_feedback as plot


class PlotPreparationTests(unittest.TestCase):
    def test_complete_and_invalid_stage(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            p={"dt_s":.002,"delay_ms":0,"observation_s":12,"nominal_heading":0,
               "seed":42,"modes":plot.MODES,
               "cases":[{"name":c} for c in plot.CASES["nominal"]]}
            (root/"provenance.json").write_text(json.dumps(p))
            (root/"nominal_gate.json").write_text('{"evaluated":true,"passed":true}')
            fields=("name","controller","stage","completed","observed_time_s",
                    "observer_post_samples","standing_again",*plot.METRICS)
            data=[(c,m,"nominal",True,12,6000,True,.3,.1,.2,.4)
                  for c in plot.CASES["nominal"] for m in plot.MODES]
            plot.save(root/"summary.csv",fields,data)
            _, result=plot.load_stage(root,"nominal")
            self.assertEqual(len(result),8)
            (root/"summary.csv").unlink()
            plot.save(root/"summary.csv",fields,data[:-1])
            with self.assertRaisesRegex(ValueError,"Missing or extra"):
                plot.load_stage(root,"nominal")

    def test_time_grid_rejects_truncation_and_shift(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"trace.csv"
            a=np.column_stack((np.arange(7000)*.002,np.zeros(7000)))
            plot.save(path,("t","v"),a)
            self.assertEqual(plot.trace(path,("t","v"),0).shape,(7000,2))
            with self.assertRaisesRegex(ValueError,"sample grid"):
                plot.trace(path,("t","v"),.002)
            path.unlink()
            plot.save(path,("t","v"),a[:-1])
            with self.assertRaisesRegex(ValueError,"Incomplete"):
                plot.trace(path,("t","v"),0)


if __name__=="__main__":
    unittest.main()
