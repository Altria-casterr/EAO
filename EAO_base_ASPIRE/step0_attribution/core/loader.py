"""Standardized loader for ASPIRE recorded run directories (100% read-only & non-privileged).

Reads ONLY the public run directory files written by ``cap_harness``:
  - ``run.json`` & ``outcome.json``
  - ``source/program.py`` & ``source/program-result.json``
  - ``trace/events.jsonl`` & ``trace/calls/call-XXXXXX-*/{input,output,error}.json``
  - ``episode/steps.jsonl``
  - ``media/keyframes/*/metadata.json`` + PNG images
  - ``media/overlays/sam3-*.{png,json}``
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any

import numpy as np

MOTION_TOOL_NAMES = frozenset(
    {
        "step",
        "execute_trajectory",
        "set_gripper",
        "set_grippers",
        "move_to_joints",
        "move_to_pose",
        "move_synchronized",
        "open_gripper",
        "close_gripper",
        "go_home",
    }
)


@dataclass
class StepSliceStats:
    step_start: int
    step_end: int
    ticks: int
    jaw_start: float
    jaw_end: float
    jaw_min: float
    jaw_max: float
    jaw_max_drop: float
    eef_start: list[float]
    eef_end: list[float]
    eef_displacement_m: float


@dataclass
class KeyframeRef:
    label: str
    step_index: int
    camera_pngs: dict[str, Path]


@dataclass
class OverlayRef:
    png_path: Path
    json_path: Path
    candidates: list[dict[str, Any]]


@dataclass
class AlignedCall:
    call_order: int
    span_id: str
    name: str
    ok: bool
    duration_s: float
    call_dir: Path | None
    inputs: dict[str, Any]
    outputs: dict[str, Any]
    error_code: str | None
    error_message: str | None
    terminated_flag: bool
    requested_position: list[float] | None = None
    requested_tolerance: float | None = None
    final_position_error_m: float | None = None
    before_keyframe: KeyframeRef | None = None
    after_keyframe: KeyframeRef | None = None
    step_slice: StepSliceStats | None = None
    overlays: list[OverlayRef] = field(default_factory=list)


@dataclass
class LoadedRun:
    run_dir: Path
    run_meta: dict[str, Any]
    outcome: dict[str, Any]
    program_source: str
    program_result: Any
    top_calls: list[AlignedCall]
    keyframes: list[KeyframeRef]
    overlays: list[OverlayRef]
    steps: list[dict[str, Any]]

    @property
    def task_language(self) -> str:
        if isinstance(self.program_result, dict) and isinstance(self.program_result.get("language"), str):
            return self.program_result["language"]
        reset_path = self.run_dir / "episode" / "reset.json"
        if reset_path.is_file():
            reset_data = json.loads(reset_path.read_text(encoding="utf-8"))
            lang = (
                reset_data.get("observation", {})
                .get("task_context", {})
                .get("language")
            )
            if isinstance(lang, str):
                return lang
        return str(self.run_meta.get("task_name", ""))


def _read_json(path: Path) -> Any:
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def _extract_array_list(val: Any) -> list[float] | None:
    if isinstance(val, list) and all(isinstance(x, (int, float)) for x in val):
        return [float(x) for x in val]
    if isinstance(val, dict) and "$array_inline" in val:
        arr = val["$array_inline"]
        if isinstance(arr, list) and arr and isinstance(arr[0], (int, float)):
            return [float(x) for x in arr]
    return None


def _parse_pose_arg(inputs: dict[str, Any]) -> tuple[list[float] | None, float | None]:
    args = inputs.get("args", [])
    kwargs = inputs.get("kwargs", {})
    pos = None
    if args and isinstance(args[0], dict):
        first = args[0]
        if first.get("$type") == "Pose" or "position" in first:
            pos = _extract_array_list(first.get("position"))
    tol = kwargs.get("tolerance")
    return pos, (float(tol) if isinstance(tol, (int, float)) else None)


def _compute_step_slice(
    steps: list[dict[str, Any]],
    step_start: int,
    step_end: int,
    fallback_state: dict[str, Any] | None = None,
) -> StepSliceStats | None:
    window = [s for s in steps if step_start < int(s.get("step_index", -1)) <= step_end]
    prev = [s for s in steps if int(s.get("step_index", -1)) <= step_start]
    if not window and not prev and not fallback_state:
        return None

    def state_jaw_eef(rec: dict[str, Any]) -> tuple[float, list[float]]:
        rs = rec.get("robot_state") or {}
        grips = rs.get("gripper_positions") or {}
        jaw = float(next(iter(grips.values()), 0.0))
        eefs = rs.get("end_effector_poses") or {}
        first_eef = next(iter(eefs.values()), {})
        pos = _extract_array_list(first_eef.get("position")) or [0.0, 0.0, 0.0]
        return jaw, pos

    if prev:
        j0, p0 = state_jaw_eef(prev[-1])
    elif window:
        j0, p0 = state_jaw_eef(window[0])
    else:
        j0, p0 = 0.0, [0.0, 0.0, 0.0]

    jaws = [j0]
    positions = [p0]
    for s in window:
        ji, pi = state_jaw_eef(s)
        jaws.append(ji)
        positions.append(pi)

    # Maximum drop from running peak jaw width during the motion slice (slip detector!)
    peak = jaws[0]
    max_drop = 0.0
    for j in jaws[1:]:
        if j > peak:
            peak = j
        drop = peak - j
        if drop > max_drop:
            max_drop = drop

    disp = float(np.linalg.norm(np.asarray(positions[-1]) - np.asarray(positions[0])))
    return StepSliceStats(
        step_start=step_start,
        step_end=step_end,
        ticks=len(window),
        jaw_start=round(jaws[0], 4),
        jaw_end=round(jaws[-1], 4),
        jaw_min=round(min(jaws), 4),
        jaw_max=round(max(jaws), 4),
        jaw_max_drop=round(max_drop, 4),
        eef_start=[round(x, 4) for x in positions[0]],
        eef_end=[round(x, 4) for x in positions[-1]],
        eef_displacement_m=round(disp, 4),
    )


def load_aspire_run(run_dir: str | Path) -> LoadedRun:
    root = Path(run_dir).resolve()
    run_meta = _read_json(root / "run.json")
    outcome = _read_json(root / "outcome.json")
    prog_path = root / "source" / "program.py"
    program_source = prog_path.read_text(encoding="utf-8") if prog_path.is_file() else ""
    raw_program_result = _read_json(root / "source" / "program-result.json")
    if (
        isinstance(raw_program_result, dict)
        and raw_program_result.get("$type") == "ProgramExecutionResult"
        and "result" in raw_program_result
    ):
        program_result = raw_program_result["result"]
    else:
        program_result = raw_program_result

    # Load keyframes sorted by directory index
    keyframes: list[KeyframeRef] = []
    kf_root = root / "media" / "keyframes"
    if kf_root.is_dir():
        for kf_dir in sorted(kf_root.iterdir()):
            if not kf_dir.is_dir():
                continue
            meta = _read_json(kf_dir / "metadata.json")
            cams = {}
            for cname, cinfo in (meta.get("cameras") or {}).items():
                if isinstance(cinfo, dict) and "rgb" in cinfo:
                    p = kf_dir / cinfo["rgb"]
                    if p.is_file():
                        cams[cname] = p
            keyframes.append(
                KeyframeRef(
                    label=str(meta.get("label", kf_dir.name)),
                    step_index=int(meta.get("step_index", 0)),
                    camera_pngs=cams,
                )
            )

    # Load SAM3 overlays sorted by index
    overlays: list[OverlayRef] = []
    ov_root = root / "media" / "overlays"
    if ov_root.is_dir():
        for jpath in sorted(ov_root.glob("sam3-*.json")):
            png_path = jpath.with_suffix(".png")
            meta = _read_json(jpath)
            overlays.append(
                OverlayRef(
                    png_path=png_path,
                    json_path=jpath,
                    candidates=list(meta.get("candidates") or []),
                )
            )

    # Load episode steps
    steps: list[dict[str, Any]] = []
    steps_path = root / "episode" / "steps.jsonl"
    if steps_path.is_file():
        for line in steps_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                steps.append(json.loads(line))

    # Parse trace/events.jsonl to align top-level program calls, child sam3 overlays, and keyframes
    events_path = root / "trace" / "events.jsonl"
    span_starts: dict[str, dict[str, Any]] = {}
    span_ends: dict[str, dict[str, Any]] = {}
    span_order: list[str] = []
    sam3_children_by_parent: dict[str, list[str]] = {}
    sam3_span_order: list[str] = []

    if events_path.is_file():
        for line in events_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            ev = json.loads(line)
            sid = ev.get("span_id")
            if not sid:
                continue
            if ev.get("event") == "span_start":
                span_starts[sid] = ev
                span_order.append(sid)
                if ev.get("category") == "provider" and str(ev.get("name", "")).startswith("sam3."):
                    sam3_span_order.append(sid)
                    pid = ev.get("parent_id")
                    if pid:
                        sam3_children_by_parent.setdefault(pid, []).append(sid)
            elif ev.get("event") == "span_end":
                span_ends[sid] = ev

    # Map sam3 provider spans that produced overlays onto OverlayRef
    sam3_to_overlay: dict[str, OverlayRef] = {}
    ov_cursor = 0
    for sam_sid in sam3_span_order:
        num = int(sam_sid.split("-")[1])
        matches = list((root / "trace" / "calls").glob(f"call-{num:06d}-*"))
        if matches:
            out = _read_json(matches[0] / "output.json")
            if out.get("ok") and out.get("segmentations") and ov_cursor < len(overlays):
                sam3_to_overlay[sam_sid] = overlays[ov_cursor]
                ov_cursor += 1

    # Pair motion calls with before/after keyframes in chronological order
    non_reset_kfs = [kf for kf in keyframes if kf.label != "reset"]
    kf_cursor = 0

    top_calls: list[AlignedCall] = []
    for sid in span_order:
        st = span_starts[sid]
        if st.get("category") != "program" or st.get("parent_id") is not None:
            continue
        en = span_ends.get(sid, {})
        name = str(st.get("name", ""))
        num = int(sid.split("-")[1])
        cdirs = list((root / "trace" / "calls").glob(f"call-{num:06d}-*"))
        cdir = cdirs[0] if cdirs else None
        inp = _read_json(cdir / "input.json") if cdir else {}
        out = _read_json(cdir / "output.json") if cdir else {}
        err_file = _read_json(cdir / "error.json") if cdir else {}

        err_obj = out.get("error") if isinstance(out, dict) else None
        err_code = None
        err_msg = None
        if isinstance(err_obj, dict):
            err_code = err_obj.get("code")
            err_msg = err_obj.get("message")
        elif err_file:
            err_code = err_file.get("type")
            err_msg = err_file.get("message")

        terminated_flag = bool(
            (isinstance(out, dict) and out.get("terminated") is True)
            or err_code == "terminated"
        )

        req_pos, req_tol = _parse_pose_arg(inp) if name == "move_to_pose" else (None, None)
        pos_err = None
        if isinstance(out, dict):
            ferr = out.get("final_errors") or {}
            if isinstance(ferr, dict) and "primary" in ferr and req_pos is not None:
                # Recompute exact 3D Euclidean error from final_observation if present
                fobs = out.get("final_observation") or {}
                rs = fobs.get("robot_state") or {}
                eef = (rs.get("end_effector_poses") or {}).get("primary") or {}
                actual_p = _extract_array_list(eef.get("position"))
                if actual_p is not None:
                    pos_err = round(float(np.linalg.norm(np.asarray(actual_p) - np.asarray(req_pos))), 4)

        before_kf = after_kf = None
        step_slice = None
        if name in MOTION_TOOL_NAMES:
            if kf_cursor < len(non_reset_kfs) and non_reset_kfs[kf_cursor].label.startswith("before-"):
                before_kf = non_reset_kfs[kf_cursor]
                kf_cursor += 1
            if kf_cursor < len(non_reset_kfs) and non_reset_kfs[kf_cursor].label.startswith("after-"):
                after_kf = non_reset_kfs[kf_cursor]
                kf_cursor += 1
            if before_kf and after_kf:
                step_slice = _compute_step_slice(steps, before_kf.step_index, after_kf.step_index)
                if pos_err is None and req_pos is not None and step_slice is not None:
                    pos_err = round(
                        float(np.linalg.norm(np.asarray(step_slice.eef_end) - np.asarray(req_pos))), 4
                    )

        call_overlays = [
            sam3_to_overlay[csid]
            for csid in sam3_children_by_parent.get(sid, ())
            if csid in sam3_to_overlay
        ]

        top_calls.append(
            AlignedCall(
                call_order=len(top_calls),
                span_id=sid,
                name=name,
                ok=bool(en.get("ok", True)),
                duration_s=round(float(en.get("duration_s", 0.0)), 4),
                call_dir=cdir,
                inputs=inp if isinstance(inp, dict) else {},
                outputs=out if isinstance(out, dict) else {},
                error_code=err_code,
                error_message=err_msg,
                terminated_flag=terminated_flag,
                requested_position=req_pos,
                requested_tolerance=req_tol,
                final_position_error_m=pos_err,
                before_keyframe=before_kf,
                after_keyframe=after_kf,
                step_slice=step_slice,
                overlays=call_overlays,
            )
        )

    return LoadedRun(
        run_dir=root,
        run_meta=run_meta,
        outcome=outcome,
        program_source=program_source,
        program_result=program_result,
        top_calls=top_calls,
        keyframes=keyframes,
        overlays=overlays,
        steps=steps,
    )
