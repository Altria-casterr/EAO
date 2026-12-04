"""Task-agnostic public Stage feature extractor & safe AST predicate expression evaluator.

Zero task-specific rules:
  - Extracts standardized numeric/structural telemetry per API-grounded ``PlannedStage``
    strictly from public ``cap_harness`` artifacts (``trace/``, ``episode/steps.jsonl``,
    ``source/program-result.json``, ``media/keyframes/``, ``media/overlays/``).
  - Evaluates LLM-synthesized ``metric_expr`` / ``warn_expr`` strings safely via a restricted
    Python AST whitelist (never ``eval()``), mapping outcomes to 4-valued contract states:
    ``SAT``, ``MARGINAL``, ``VIOLATED``, ``UNOBSERVABLE``.
"""

from __future__ import annotations

import ast
from dataclasses import dataclass, field
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.loader import AlignedCall, LoadedRun
from step0_attribution.core.stage_binder import MOTION_APIS, PERCEPTION_APIS, PlannedStage


@dataclass
class StageVisualRefs:
    episode_first_png: Path | None = None
    episode_last_png: Path | None = None
    stage_before_png: Path | None = None
    stage_after_png: Path | None = None
    stage_overlay_pngs: list[Path] = field(default_factory=list)


@dataclass
class StageFeatureBundle:
    stage_id: str
    phase: str
    execution_state: str
    line_span: tuple[int, int]
    code_snippet: str
    metrics: dict[str, float | int | None]
    visuals: StageVisualRefs
    call_digest: list[str]


def extract_stage_code_snippet(program_source: str, stage: PlannedStage, max_lines: int = 40) -> str:
    """Return numbered source lines covering ``stage.line_spans``."""
    src_lines = program_source.splitlines()
    picked: list[str] = []
    seen: set[int] = set()
    for start_ln, end_ln in stage.line_spans:
        lo = max(1, int(start_ln))
        hi = min(len(src_lines), int(end_ln))
        for ln in range(lo, hi + 1):
            if ln not in seen:
                seen.add(ln)
                picked.append(f"{ln:4d}: {src_lines[ln - 1]}")
            if len(picked) >= max_lines:
                break
        if len(picked) >= max_lines:
            break
    return "\n".join(picked)


def _recursive_find_key(obj: Any, target_keys: tuple[str, ...], depth: int = 0) -> Any:
    if depth > 4 or not isinstance(obj, dict):
        return None
    for k in target_keys:
        if k in obj and obj[k] is not None:
            return obj[k]
    for v in obj.values():
        if isinstance(v, dict):
            found = _recursive_find_key(v, target_keys, depth + 1)
            if found is not None:
                return found
    return None


def _infer_empty_jaw_floor(run: LoadedRun) -> float:
    """Infer empty-jaw threshold generically from logged calibration or free-space close."""
    cal_floor = _recursive_find_key(run.program_result, ("hold_floor",))
    if isinstance(cal_floor, (int, float)):
        return round(float(cal_floor), 4)

    # Check if an early close_gripper happened in free space before any motion call
    saw_motion = False
    for c in run.top_calls:
        if c.name in MOTION_APIS:
            saw_motion = True
        elif c.name == "close_gripper" and not saw_motion and c.step_slice is not None:
            return round(float(c.step_slice.jaw_end) + 0.085, 4)
    return 0.085


def _extract_logged_cloud_spans(program_result: Any) -> tuple[float | None, float | None]:
    if not isinstance(program_result, dict):
        return None, None
    tgt = program_result.get("selected_target") or program_result.get("target")
    if isinstance(tgt, dict):
        sx = tgt.get("span_x")
        sy = tgt.get("span_y")
        if isinstance(sx, (int, float)) and isinstance(sy, (int, float)):
            return round(min(float(sx), float(sy)), 4), round(max(float(sx), float(sy)), 4)
        summary = tgt.get("summary")
        if isinstance(summary, dict):
            sx2 = summary.get("span_x")
            sy2 = summary.get("span_y")
            if isinstance(sx2, (int, float)) and isinstance(sy2, (int, float)):
                return round(min(float(sx2), float(sy2)), 4), round(max(float(sx2), float(sy2)), 4)
    return None, None


def _pick_camera_png(kf_pngs: dict[str, Path]) -> Path | None:
    for preferred in ("agentview", "head"):
        if preferred in kf_pngs:
            return kf_pngs[preferred]
    return next(iter(kf_pngs.values()), None)


def extract_all_stage_features(
    run: LoadedRun,
    stages: list[PlannedStage],
) -> dict[str, StageFeatureBundle]:
    """Extract standardized public telemetry & visual references for every stage."""
    empty_floor = _infer_empty_jaw_floor(run)
    min_xy_span, max_xy_span = _extract_logged_cloud_spans(run.program_result)
    planned_stroke_raw = _recursive_find_key(run.program_result, ("pull_distance", "drag_distance"))
    planned_stroke = float(planned_stroke_raw) if isinstance(planned_stroke_raw, (int, float)) else None
    opened_by_raw = _recursive_find_key(run.program_result, ("opened_by",))
    logged_opened_by = float(opened_by_raw) if isinstance(opened_by_raw, (int, float)) else None

    ep_first_png = _pick_camera_png(run.keyframes[0].camera_pngs) if run.keyframes else None
    ep_last_png = _pick_camera_png(run.keyframes[-1].camera_pngs) if run.keyframes else None

    max_steps_cfg = int(run.run_meta.get("max_steps") or 2000)
    ep_steps_exec = int(run.outcome.get("steps_executed") or len(run.steps) or 0)

    # Identify zero-tick calls executed AFTER environment termination (cleanup artifacts),
    # while keeping the terminal action itself (which had ticks > 0) in active_calls!
    zero_tick_post_term_orders: set[int] = set()
    term_induced_non_error_orders: set[int] = set()
    saw_env_term = False
    for c in run.top_calls:
        is_env_term_err = (
            c.terminated_flag
            or c.error_code == "terminated"
            or (isinstance(c.outputs, dict) and c.outputs.get("status") == "terminated")
        ) and ep_steps_exec < max_steps_cfg
        ticks = c.step_slice.ticks if c.step_slice is not None else 0
        if saw_env_term and ticks == 0 and not c.ok:
            zero_tick_post_term_orders.add(c.call_order)
        elif is_env_term_err:
            term_induced_non_error_orders.add(c.call_order)
        if c.terminated_flag or is_env_term_err:
            saw_env_term = True

    bundles: dict[str, StageFeatureBundle] = {}
    currently_closed = False
    task_succeeded_early = bool(saw_env_term and run.outcome.get("task_success"))
    running_last_png: Path | None = ep_first_png

    def _first_future_before_png(start_stage_idx: int) -> Path | None:
        for fut_st in stages[start_stage_idx + 1 :]:
            for ci in fut_st.matched_call_indices:
                bkf = run.top_calls[ci].before_keyframe
                if bkf is not None:
                    png = _pick_camera_png(bkf.camera_pngs)
                    if png is not None:
                        return png
        return None

    for idx, st in enumerate(stages):
        next_st = stages[idx + 1] if idx + 1 < len(stages) else None
        any_future_exec = any(s.execution_state != "NOT_REACHED" for s in stages[idx + 1 :])
        downstream_reached = 1 if (next_st is None or any_future_exec or task_succeeded_early) else 0
        calls: list[AlignedCall] = [run.top_calls[i] for i in st.matched_call_indices]
        active_calls = [c for c in calls if c.call_order not in zero_tick_post_term_orders]

        seg_calls = [c for c in active_calls if c.name in ("segment_text", "localize_object")]
        seg_nonempty = 0
        seg_masks_total = 0
        seg_top_score = 0.0
        for sc in seg_calls:
            segs = sc.outputs.get("segmentations")
            if isinstance(segs, list) and len(segs) > 0:
                seg_nonempty += 1
                seg_masks_total += len(segs)
                for item in segs:
                    if isinstance(item, dict) and isinstance(item.get("score"), (int, float)):
                        seg_top_score = max(seg_top_score, float(item["score"]))
            elif sc.ok and sc.outputs.get("point_cloud"):
                seg_nonempty += 1
                seg_masks_total += 1

        pc_calls = [c for c in active_calls if c.name == "mask_to_point_cloud"]
        pc_nonempty = sum(1 for pc in pc_calls if pc.ok and pc.outputs.get("points") is not False)

        motion_calls = [c for c in active_calls if c.name in MOTION_APIS]
        motion_ok_calls = sum(1 for mc in motion_calls if mc.ok)
        last_motion_ok: int | None = (1 if motion_calls[-1].ok else 0) if motion_calls else None
        last_pos_err_m: float | None = None
        last_tol_m: float | None = None
        pos_err_ratio: float | None = None
        max_pos_err_m: float | None = None

        if motion_calls:
            errs = [mc.final_position_error_m for mc in motion_calls if mc.final_position_error_m is not None]
            if errs:
                max_pos_err_m = round(max(errs), 5)
            lm = motion_calls[-1]
            if lm.final_position_error_m is not None:
                last_pos_err_m = round(float(lm.final_position_error_m), 5)
                last_tol_m = round(float(lm.requested_tolerance or 0.01), 5)
                pos_err_ratio = round(last_pos_err_m / max(last_tol_m, 0.005), 4)

        close_calls = [c for c in active_calls if c.name == "close_gripper"]
        open_calls = [c for c in active_calls if c.name == "open_gripper"]
        grip_ops = [c for c in active_calls if c.name in ("close_gripper", "open_gripper")]

        post_close_jaw: float | None = None
        grip_clearance: float | None = None
        # Only report held-grip jaw clearance when the stage leaves the gripper CLOSED at stage exit
        # (excludes free-space calibration stages `open -> close -> open` that end open!)
        if close_calls and grip_ops and grip_ops[-1].name == "close_gripper":
            lc = close_calls[-1]
            if lc.step_slice is not None:
                post_close_jaw = round(float(lc.step_slice.jaw_end), 4)
            lc_idx = active_calls.index(lc)
            after_close_moves = [
                c for c in active_calls[lc_idx + 1 :] if c.name in MOTION_APIS and c.step_slice is not None
            ]
            if after_close_moves:
                post_close_jaw = round(float(after_close_moves[-1].step_slice.jaw_end), 4)
            if post_close_jaw is not None:
                grip_clearance = round(post_close_jaw - empty_floor, 4)

        # Track closed-gripper motion segments inside this stage
        closed_moves: list[AlignedCall] = []
        held_eef_travel = 0.0
        for c in active_calls:
            if c.name == "close_gripper":
                currently_closed = True
            elif c.name == "open_gripper":
                currently_closed = False
            elif c.name in MOTION_APIS and currently_closed and c.step_slice is not None:
                closed_moves.append(c)
                if c.step_slice.jaw_end > empty_floor:
                    held_eef_travel += float(c.step_slice.eef_displacement_m)

        if logged_opened_by is not None and st.phase == "manipulate":
            held_eef_travel = min(held_eef_travel, logged_opened_by) if held_eef_travel > 0 else logged_opened_by

        closed_final_jaw: float | None = None
        closed_max_drop: float | None = None
        if closed_moves and closed_moves[-1].step_slice is not None:
            closed_final_jaw = round(float(closed_moves[-1].step_slice.jaw_end), 4)
            closed_max_drop = round(
                max(float(m.step_slice.jaw_max_drop) for m in closed_moves if m.step_slice is not None),
                4,
            )

        # Collect visual references for this stage
        st_before: Path | None = None
        st_after: Path | None = None
        overlays: list[Path] = []
        for c in calls:
            if st_before is None and c.before_keyframe is not None:
                st_before = _pick_camera_png(c.before_keyframe.camera_pngs)
            if c.after_keyframe is not None:
                cand_after = _pick_camera_png(c.after_keyframe.camera_pngs)
                if cand_after is not None:
                    st_after = cand_after
            for ov in c.overlays:
                if ov.png_path.is_file() and len(overlays) < 3:
                    overlays.append(ov.png_path)

        digest: list[str] = []
        for c in calls[:12]:
            tag = (
                " [POST_TERM_IGNORED]"
                if c.call_order in (zero_tick_post_term_orders | term_induced_non_error_orders)
                else ""
            )
            err_s = f" err={c.final_position_error_m*1000:.1f}mm" if c.final_position_error_m is not None else ""
            jaw_s = (
                f" jaw={c.step_slice.jaw_start:.3f}->{c.step_slice.jaw_end:.3f}"
                if c.step_slice is not None
                else ""
            )
            digest.append(f"#{c.call_order} {c.name}(ok={c.ok}{err_s}{jaw_s}){tag}")

        active_fail_cnt = sum(
            1 for c in active_calls if (not c.ok) and (c.call_order not in term_induced_non_error_orders)
        )

        metrics: dict[str, float | int | None] = {
            "reached": 1 if st.execution_state != "NOT_REACHED" else 0,
            "downstream_reached": downstream_reached,
            "calls_total": len(calls),
            "active_calls_total": len(active_calls),
            "active_fail_calls": active_fail_cnt,
            "post_termination_calls": len(zero_tick_post_term_orders | term_induced_non_error_orders),
            "seg_calls": len(seg_calls),
            "seg_nonempty_calls": seg_nonempty,
            "seg_masks_total": seg_masks_total,
            "seg_top_score": round(seg_top_score, 4) if seg_calls else None,
            "pc_calls": len(pc_calls),
            "pc_nonempty_calls": pc_nonempty,
            "logged_min_xy_span_m": min_xy_span if st.phase == "perceive" else None,
            "logged_max_xy_span_m": max_xy_span if st.phase == "perceive" else None,
            "motion_calls": len(motion_calls),
            "motion_ok_calls": motion_ok_calls,
            "last_motion_ok": last_motion_ok,
            "last_pos_err_m": last_pos_err_m,
            "last_tol_m": last_tol_m,
            "pos_err_to_tol_ratio": pos_err_ratio,
            "max_pos_err_m": max_pos_err_m,
            "empty_jaw_floor": empty_floor,
            "close_calls": len(close_calls),
            "open_calls": len(open_calls),
            "post_close_jaw": post_close_jaw,
            "grip_clearance_above_floor": grip_clearance,
            "closed_move_count": len(closed_moves),
            "closed_move_final_jaw": closed_final_jaw,
            "closed_move_max_jaw_drop": closed_max_drop,
            "closed_move_eef_travel_m": round(held_eef_travel, 4) if closed_moves else None,
            "logged_target_stroke_m": planned_stroke if st.phase == "manipulate" else None,
        }

        if st.phase == "perceive" and st_before is None and st_after is None:
            vis_before = running_last_png or ep_first_png
            vis_after = overlays[-1] if overlays else (_first_future_before_png(idx) or vis_before)
        else:
            vis_before = st_before or running_last_png or ep_first_png
            vis_after = st_after or ep_last_png
        if st_after is not None:
            running_last_png = st_after
        elif st_before is not None:
            running_last_png = st_before

        bundles[st.stage_id] = StageFeatureBundle(
            stage_id=st.stage_id,
            phase=st.phase,
            execution_state=st.execution_state,
            line_span=st.primary_line_span,
            code_snippet=extract_stage_code_snippet(run.program_source, st),
            metrics=metrics,
            visuals=StageVisualRefs(
                episode_first_png=ep_first_png,
                episode_last_png=ep_last_png,
                stage_before_png=vis_before,
                stage_after_png=vis_after,
                stage_overlay_pngs=overlays,
            ),
            call_digest=digest,
        )

    return bundles


class _NoneMetricError(Exception):
    """Raised when an expression references a Stage metric whose value is None."""


class SafePredicateExprEvaluator:
    """Whitelisted AST arithmetic/boolean evaluator for LLM-generated contract predicates."""

    _SAFE_FUNCS = {"min": min, "max": max, "abs": abs}

    @classmethod
    def _eval_node(cls, node: ast.AST, env: dict[str, float | int | None]) -> Any:
        if isinstance(node, ast.Expression):
            return cls._eval_node(node.body, env)
        if isinstance(node, ast.Constant):
            if isinstance(node.value, (int, float, bool)):
                return node.value
            if node.value is None:
                return None
            raise ValueError(f"Unsupported constant: {node.value!r}")
        if isinstance(node, ast.Name):
            if node.id == "True":
                return True
            if node.id == "False":
                return False
            if node.id == "None":
                return None
            if node.id not in env:
                raise KeyError(f"Unknown metric name: {node.id}")
            val = env[node.id]
            if val is None:
                raise _NoneMetricError(node.id)
            return val
        if isinstance(node, ast.UnaryOp):
            operand = cls._eval_node(node.operand, env)
            if isinstance(node.op, ast.Not):
                return not bool(operand)
            if isinstance(node.op, ast.USub):
                return -float(operand)
            if isinstance(node.op, ast.UAdd):
                return +float(operand)
            raise ValueError("Unsupported unary op")
        if isinstance(node, ast.BinOp):
            left = float(cls._eval_node(node.left, env))
            right = float(cls._eval_node(node.right, env))
            if isinstance(node.op, ast.Add):
                return left + right
            if isinstance(node.op, ast.Sub):
                return left - right
            if isinstance(node.op, ast.Mult):
                return left * right
            if isinstance(node.op, ast.Div):
                return left / right if abs(right) > 1e-9 else 0.0
            raise ValueError("Unsupported binary op")
        if isinstance(node, ast.BoolOp):
            if isinstance(node.op, ast.And):
                for v in node.values:
                    if not bool(cls._eval_node(v, env)):
                        return False
                return True
            if isinstance(node.op, ast.Or):
                last_exc: Exception | None = None
                for v in node.values:
                    try:
                        if bool(cls._eval_node(v, env)):
                            return True
                    except _NoneMetricError as exc:
                        last_exc = exc
                if last_exc is not None:
                    raise last_exc
                return False
            raise ValueError("Unsupported bool op")
        if isinstance(node, ast.Compare):
            left_val = cls._eval_node(node.left, env)
            for op, comp in zip(node.ops, node.comparators):
                # Support `x is None` / `x is not None` without triggering _NoneMetricError
                if isinstance(op, (ast.Is, ast.IsNot)) and isinstance(comp, ast.Constant) and comp.value is None:
                    res = (left_val is None) if isinstance(op, ast.Is) else (left_val is not None)
                else:
                    right_val = cls._eval_node(comp, env)
                    if isinstance(op, ast.Lt):
                        res = left_val < right_val
                    elif isinstance(op, ast.LtE):
                        res = left_val <= right_val
                    elif isinstance(op, ast.Gt):
                        res = left_val > right_val
                    elif isinstance(op, ast.GtE):
                        res = left_val >= right_val
                    elif isinstance(op, ast.Eq):
                        res = left_val == right_val
                    elif isinstance(op, ast.NotEq):
                        res = left_val != right_val
                    else:
                        raise ValueError("Unsupported comparison operator")
                    left_val = right_val
                if not res:
                    return False
            return True
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in cls._SAFE_FUNCS:
            fn = cls._SAFE_FUNCS[node.func.id]
            args = [cls._eval_node(a, env) for a in node.args]
            return fn(*args)
        raise ValueError(f"Unsupported AST construct in predicate: {type(node).__name__}")

    @classmethod
    def evaluate(
        cls,
        pass_expr: str,
        metrics: dict[str, float | int | None],
        warn_expr: str | None = None,
    ) -> tuple[str, float, str]:
        """Return ``(status, margin, explanation)`` in 4-valued contract logic."""
        try:
            tree = ast.parse(pass_expr.strip(), mode="eval")
            passed = bool(cls._eval_node(tree, metrics))
        except _NoneMetricError as miss:
            return "UNOBSERVABLE", 0.50, f"metric '{miss}' is None/unobservable in this stage"
        except Exception as exc:
            return "UNOBSERVABLE", 0.50, f"predicate expression parse/eval skipped ({exc})"

        # Collect compact values of referenced variables for transparent audit evidence
        referenced: list[str] = []
        for sub in ast.walk(tree):
            if isinstance(sub, ast.Name) and sub.id in metrics and sub.id not in referenced:
                referenced.append(sub.id)
        kv_str = ", ".join(f"{k}={metrics[k]}" for k in referenced)

        if not passed:
            return "VIOLATED", 0.0, f"failed `{pass_expr}` [{kv_str}]"

        if warn_expr and warn_expr.strip():
            try:
                w_tree = ast.parse(warn_expr.strip(), mode="eval")
                warned = bool(cls._eval_node(w_tree, metrics))
                if warned:
                    return "MARGINAL", 0.18, f"passed `{pass_expr}` but triggered low-margin `{warn_expr}` [{kv_str}]"
            except Exception:
                pass

        return "SAT", 0.92, f"satisfied `{pass_expr}` [{kv_str}]"
