# SO-101 arm in MuJoCo: starting pose and move to pose

Load the **SO-101** robot arm in **MuJoCo**, put it in the starting pose read from the real
arm, then move it smoothly to a target pose and back, with joint angles in degrees like the real robot uses.

![SO-101 moving to a pose in MuJoCo](videos/so101_mujoco_move_to_pose.gif)

Full video: [videos/so101_mujoco_move_to_pose.mp4](videos/so101_mujoco_move_to_pose.mp4) (two runs, different
camera distance).

## How it works
1. **Load** the robot from `model/scene.xml`.
2. **Starting pose** (degrees, gripper 0–100):

   | shoulder pan | shoulder lift | elbow flex | wrist flex | wrist roll | gripper |
   |---|---|---|---|---|---|
   | −5.5 | −90.0 | 85.9 | 42.7 | −18.0 | 5.1 |

   `set_initial_pose` places the arm there instantly, and `send_position_command` tells its motors to stay there.
3. **Move:** `move_to_pose` interpolates every joint linearly from where the arm is to the target, all straight
   (0°) in 2 s. Then `hold_position` holds for 2 s, the arm moves back to the starting pose, and holds again.

The helpers in [`so101_mujoco_utils.py`](so101_mujoco_utils.py) convert between degrees (what the real arm and
these scripts use) and radians (what MuJoCo uses).

## Files
| file | what it is |
|---|---|
| `run_mujoco_simulation_startingpose.py` | holds the arm in the starting pose for 30 s |
| `run_mujoco_simulation.py` | starting pose → target pose → back (the video) |
| `so101_mujoco_utils.py` | set a pose, send position commands, move smoothly, hold |
| `model/` | SO-101 robot description (URDF + MuJoCo), see [`model/README.md`](model/README.md) |
| `videos/` | the demo video (mp4) and its preview (gif) |

## Run it
Uses [uv](https://docs.astral.sh/uv/) and Python 3.12:
```bash
uv sync
uv run mjpython run_mujoco_simulation.py                 # Mac: mjpython (python on Linux/Windows)
uv run mjpython run_mujoco_simulation_startingpose.py
```

## Credits
- SO-101 robot model: generated from CAD with [onshape-to-robot](https://github.com/Rhoban/onshape-to-robot);
  STS3215 motor properties adapted from [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini)
  (details in [`model/README.md`](model/README.md)).
- [MuJoCo](https://mujoco.org).
