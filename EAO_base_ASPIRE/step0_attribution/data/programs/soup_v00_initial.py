# soup v00_initial.py: fails immediately due to restricted import
import math

context = get_task_context()
state = get_robot_state()
quat = state.end_effector_poses["primary"].quaternion_wxyz
norm = math.sqrt(sum(float(v) * float(v) for v in quat))
result = {"norm": norm}
