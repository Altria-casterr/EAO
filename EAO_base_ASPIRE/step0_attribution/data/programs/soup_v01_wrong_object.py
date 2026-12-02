# soup v01: runs to completion (program_ok=True) with 3 physical defects:
# 1) untrimmed raw cloud -> picks smallest raw footprint (salad bottle sliver instead of soup can)
# 2) single-step deep descent fails to converge (stops ~6cm high), closes anyway
# 3) releases at raw basket median (near-wall bias)

context = get_task_context()
state = get_robot_state()
base_frame = state.base_frame
quat_raw = state.end_effector_poses["primary"].quaternion_wxyz
q_norm = (sum(float(v) * float(v) for v in quat_raw)) ** 0.5
grasp_quat = [float(v) / q_norm for v in quat_raw]
camera = "agentview"

# Stage 1: perceive target & basket on UNTRIMMED cloud
seg_target = segment_text(camera, "alphabet soup")
candidates = []
for idx, mask in enumerate(seg_target.segmentations[:5]):
    cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
    if len(pts) < 20:
        continue
    xs = sorted(p[0] for p in pts)
    ys = sorted(p[1] for p in pts)
    zs = sorted(p[2] for p in pts)
    span_x = xs[-1] - xs[0]
    span_y = ys[-1] - ys[0]
    candidates.append({
        "index": idx,
        "points": len(pts),
        "span_x": round(span_x, 4),
        "span_y": round(span_y, 4),
        "area": span_x * span_y,
        "x_mid": xs[len(xs) // 2],
        "y_mid": ys[len(ys) // 2],
        "z_low": zs[0],
        "height": zs[-1] - zs[0],
    })

candidates.sort(key=lambda c: c["area"])
chosen = candidates[0]
target_x = chosen["x_mid"]
target_y = chosen["y_mid"]
grasp_z = chosen["z_low"] + 0.60 * chosen["height"]

seg_basket = segment_text(camera, "basket")
b_cloud = mask_to_point_cloud(seg_basket.segmentations[0], camera, target_frame=base_frame)
b_pts = [(float(p[0]), float(p[1]), float(p[2])) for p in b_cloud.points]
b_xs = sorted(p[0] for p in b_pts)
b_ys = sorted(p[1] for p in b_pts)
b_zs = sorted(p[2] for p in b_pts)
basket_x = b_xs[len(b_xs) // 2]
basket_y = b_ys[len(b_ys) // 2]
basket_top = b_zs[-1]

# Stage 2: open, hover, and single-step deep descent (no convergence check!)
open_gripper()
hover_res = move_to_pose(Pose((target_x, target_y, grasp_z + 0.14), grasp_quat, base_frame), tolerance=0.01, max_steps=150)
grasp_res = move_to_pose(Pose((target_x, target_y, grasp_z), grasp_quat, base_frame), tolerance=0.01, max_steps=124)

# Stage 3: close and lift
close_gripper()
lift_res = move_to_pose(Pose((target_x, target_y, basket_top + 0.18), grasp_quat, base_frame), tolerance=0.02, max_steps=180)

# Stage 4: transport to basket median and release
transit_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.18), grasp_quat, base_frame), tolerance=0.02, max_steps=200)
release_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.06), grasp_quat, base_frame), tolerance=0.02, max_steps=150)
open_gripper()
retract_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.22), grasp_quat, base_frame), tolerance=0.02, max_steps=150)

result = {
    "candidates": candidates,
    "selected_target": chosen,
    "grasp_converged": bool(grasp_res.ok),
    "lift_converged": bool(lift_res.ok),
}
