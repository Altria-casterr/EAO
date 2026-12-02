# drawer v01_handle_gate.py: fixes perception, but issues single unverified approach & unverified drag
context = get_task_context()
state = get_robot_state()
obs = get_observation()
base_frame = state.base_frame
camera = "agentview"
quat_raw = state.end_effector_poses["primary"].quaternion_wxyz
qn = (sum(float(v) * float(v) for v in quat_raw)) ** 0.5
orientation = [float(v) / qn for v in quat_raw]

def quantile(vals, frac):
    s = sorted(float(v) for v in vals)
    return s[int((len(s) - 1) * frac)] if s else 0.0

# Stage 1: consensus handle clusters & protruding slab
prompts = ("drawer handle", "metal handle", "handle", "drawer pull")
clusters = []
for prompt in prompts:
    seg = segment_text(camera, prompt)
    if not seg.ok or not seg.segmentations:
        continue
    top_s = max(float(m.score) for m in seg.segmentations[:5])
    for mask in seg.segmentations[:5]:
        if float(mask.score) < 0.5 * top_s:
            continue
        cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
        if len(pts) < 25:
            continue
        cz = quantile([p[2] for p in pts], 0.5)
        matched = None
        for cl in clusters:
            if abs(cl["cz"] - cz) <= 0.035:
                matched = cl
                break
        if matched is None:
            clusters.append({"cz": cz, "prompts": [prompt], "pts": list(pts)})
        else:
            matched["pts"].extend(pts)
            if prompt not in matched["prompts"]:
                matched["prompts"].append(prompt)

consensus = [c for c in clusters if len(c["prompts"]) >= 2]
consensus.sort(key=lambda c: c["cz"])
middle = consensus[len(consensus) // 2]

ys = [p[1] for p in middle["pts"]]
y_cut = quantile(ys, 0.2) + 0.5 * (quantile(ys, 0.98) - quantile(ys, 0.2))
slab = [p for p in middle["pts"] if p[1] >= y_cut]
hx = quantile([p[0] for p in slab], 0.5)
hy = quantile([p[1] for p in slab], 0.5)
hz = quantile([p[2] for p in slab], 0.5)
bar_len = max(p[0] for p in slab) - min(p[0] for p in slab)
drag_dist = max(0.12, min(0.26, 2.0 * bar_len))

solved = solve_ik(Pose((hx, hy, hz), orientation, base_frame))

# Stage 2: single-shot hover, standoff, contact (does NOT check servo shortfall!)
open_gripper()
hover_res = move_to_pose(Pose((hx, hy + 0.10, hz + 0.06), orientation, base_frame), tolerance=0.015, max_steps=150)
stand_res = move_to_pose(Pose((hx, hy + 0.10, hz), orientation, base_frame), tolerance=0.01, max_steps=150)
contact_res = move_to_pose(Pose((hx, hy, hz), orientation, base_frame), tolerance=0.005, max_steps=120)

# Stage 3: close gripper (does NOT verify jaw > empty_jaw!) + 3 staged pulls
close_res = close_gripper()
jaw_after_close = float(get_robot_state().gripper_positions["primary"])

pull_records = []
for frac in (0.4, 0.75, 1.0):
    p_res = move_to_pose(
        Pose((hx, hy + frac * drag_dist, hz), orientation, base_frame),
        tolerance=0.015,
        max_steps=150,
    )
    pull_records.append({
        "frac": frac,
        "ok": bool(p_res.ok),
        "jaw": round(float(get_robot_state().gripper_positions["primary"]), 3),
    })

# Stage 4: release, retreat, and re-observe displacement
open_gripper()
retreat_res = move_to_pose(Pose((hx, hy + drag_dist + 0.08, hz + 0.06), orientation, base_frame), tolerance=0.02, max_steps=150)

re_seg = segment_text(camera, "drawer handle")
disp_m = 0.0
if re_seg.ok:
    for mask in re_seg.segmentations[:5]:
        c2 = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts2 = [(float(p[0]), float(p[1]), float(p[2])) for p in c2.points]
        cz2 = quantile([p[2] for p in pts2], 0.5)
        if abs(cz2 - middle["cz"]) <= 0.04:
            ys2 = [p[1] for p in pts2]
            y_cut2 = quantile(ys2, 0.2) + 0.5 * (quantile(ys2, 0.98) - quantile(ys2, 0.2))
            slab2 = [p for p in pts2 if p[1] >= y_cut2]
            disp_m = quantile([p[1] for p in slab2], 0.5) - hy
            break

result = {
    "levels": [round(c["cz"], 3) for c in consensus],
    "handle": [round(hx, 4), round(hy, 4), round(hz, 4)],
    "contact_ok": bool(contact_res.ok),
    "jaw_after_close": round(jaw_after_close, 3),
    "pulls": pull_records,
    "displacement_m": round(disp_m, 4),
}
