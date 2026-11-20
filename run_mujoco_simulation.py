

import mujoco
import mujoco.viewer
from so101_mujoco_utils import (
    set_initial_pose,
    send_position_command,
    move_to_pose,
    hold_position,
)

m = mujoco.MjModel.from_xml_path('model/scene.xml')
d = mujoco.MjData(m)

starting_position = {
    'shoulder_pan':   -5.5,   # limit +/-110
    'shoulder_lift': -90.0,   # limit +/-100
    'elbow_flex':     85.9,   # limit +/-96.8
    'wrist_flex':     42.7,   # limit +/-95
    'wrist_roll':    -18.0,   # limit -157.2 to 162.8
    'gripper':        5.1,   # 0-100 range
}

desired_position = {
    'shoulder_pan':   0.0,
    'shoulder_lift':  0.0,
    'elbow_flex':     0.0,
    'wrist_flex':     0.0,
    'wrist_roll':     0.0,
    'gripper':        0.0,
}

move_time = 2.0   # seconds to reach the desired position
hold_time = 2.0   # seconds to hold there



lead_in_time  = 2.0
lead_out_time = 5.0


set_initial_pose(d, starting_position)        # where the arm IS
send_position_command(d, starting_position)   # where it should STAY
mujoco.mj_forward(m, d)                       # refresh derived quantities

with mujoco.viewer.launch_passive(m, d) as viewer:


    hold_position(m, d, viewer, lead_in_time)


    move_to_pose(m, d, viewer, desired_position, move_time)

    hold_position(m, d, viewer, hold_time)


    move_to_pose(m, d, viewer, starting_position, move_time)


    hold_position(m, d, viewer, lead_out_time)
