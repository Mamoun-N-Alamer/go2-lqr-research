# How to run (no Claude needed)

Open a terminal on the desktop and run:

    cd ~/Desktop/go2-lqr-research

## Open the Go2 in MuJoCo (simulation only)

    .venv/bin/python -m mujoco.viewer --mjcf=unitree_mujoco/unitree_robots/go2/scene.xml

The robot collapses because no controller drives the motors. Space pauses; close the window to quit.

## Run the tests

    .venv/bin/python -m unittest discover -s tests -v

## Reproduce the model results

    .venv/bin/python -m models.standing_analysis

## Notes

- What has been done so far: docs/progress.md. Plan for the modelling work: docs/standing-model-plan.md.
- Do not move or rename this folder: .venv stores its full path. If you must, delete .venv and recreate it:

      python3 -m venv --without-pip .venv
      curl -fsS https://bootstrap.pypa.io/get-pip.py -o /tmp/get-pip.py
      .venv/bin/python /tmp/get-pip.py
      .venv/bin/python -m pip install mujoco==3.17.0 numpy==2.2.6 scipy==1.15.3 matplotlib==3.10.9
