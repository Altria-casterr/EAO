# drawer v00_initial.py: whole-mask thin-Z gate (<= 0.04m) rejects all handle masks -> 0 motion steps
context = get_task_context()
state = get_robot_state()
obs = get_observation()
base_frame = state.base_frame
camera = "agentview"

prompts = ("drawer handle", "metal handle", "handle", "drawer pull")
bar_candidates = []
rejected_spans = []
for prompt in prompts:
    seg = segment_text(camera, prompt)
    if not seg.ok:
        continue
    for mask in seg.segmentations[:5]:
        cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
        if len(pts) < 25:
            continue
        zs = [p[2] for p in pts]
        z_span = max(zs) - min(zs)
        if z_span <= 0.04:
            bar_candidates.append({"prompt": prompt, "z_span": round(z_span, 4), "pts": pts})
        else:
            rejected_spans.append(round(z_span, 4))

cab = localize_object("cabinet", camera_name=camera, target_frame=base_frame)

if not bar_candidates:
    result = {
        "bar_candidates": [],
        "levels": [],
        "rejected_z_spans": rejected_spans[:6],
        "notes": ["no thin handle-bar segmentation: drawer handle not located"],
    }
else:
    chosen = bar_candidates[0]
    cx = sum(p[0] for p in chosen["pts"]) / len(chosen["pts"])
    cy = sum(p[1] for p in chosen["pts"]) / len(chosen["pts"])
    cz = sum(p[2] for p in chosen["pts"]) / len(chosen["pts"])
    quat = state.end_effector_poses["primary"].quaternion_wxyz
    open_gripper()
    move_to_pose(Pose((cx, cy + 0.10, cz), quat, base_frame), tolerance=0.01, max_steps=150)
    move_to_pose(Pose((cx, cy, cz), quat, base_frame), tolerance=0.01, max_steps=150)
    close_gripper()
    move_to_pose(Pose((cx, cy + 0.16, cz), quat, base_frame), tolerance=0.02, max_steps=200)
    open_gripper()
    result = {"bar_candidates": len(bar_candidates)}
