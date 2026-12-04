"""Continuous Calibrated Multimodal Semantic Deviation & Explicit Goal/Pre/Done/Readiness/Evidence Contracts.

Resolves all three Step 1 limitations:
  1. Explicit 5-Part Stage Specification matching ``整理论文思路.md``:
     ``Goal`` (semantic subgoal), ``Pre`` (entry preconditions), ``Done`` (Completion predicates),
     ``Readiness`` (handoff safety margin for next stage), ``Evidence`` (all + decisive judgments).
  2. Continuous Normalized Hinge Margin & Deviation $D(s) \in [0, 1.5]$:
     Replaces Step 1's 3-bucket constants (``0.92 / 0.18 / 0.0``) with smooth continuous distance
     evaluation over AST comparison boundaries, plus ``episode_terminated_early`` exemption so
     early environment goal completion never triggers false stroke-shortfall alarms.
  3. Structured Calibrated VLM Semantic Deviation:
     Eliminates raw VLM float hallucination by querying 3 discrete observables
     (``target_identity_match``, ``subgoal_progress``, ``occlusion_visibility``) and calibrating
     them deterministically alongside physical trajectory state.
"""

from __future__ import annotations

import ast
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.contracts import PredicateResult
from step0_attribution.core.loader import LoadedRun
from step0_attribution.core.stage_binder import PlannedStage
from step1_real_eval.core.llm_backends import LLMBackend
from step1_real_eval.core.stage_features import (
    SafePredicateExprEvaluator,
    StageFeatureBundle,
    _NoneMetricError,
    extract_all_stage_features,
    extract_stage_code_snippet,
)
from step1_real_eval.core.zero_shot_contracts import SynthesizedPredicateSpec


@dataclass
class StructuredStageContractEval:
    stage_id: str
    phase: str
    goal: str  # Goal: 语义子目标
    precondition: str  # Pre: 前置条件
    completion_status: str  # Done 状态
    readiness_status: str  # Readiness 状态
    execution_state: str
    completion_deviation: float  # Continuous [0.0, 1.5]
    readiness_deviation: float  # Continuous [0.0, 1.5]
    deviation_score: float  # Combined continuous stage deviation D(s) in [0.0, 1.5]
    predicates: list[PredicateResult] = field(default_factory=list)  # Evidence (all + decisive)


def enrich_long_horizon_features(
    run: LoadedRun,
    stages: list[PlannedStage],
) -> dict[str, StageFeatureBundle]:
    """Extract stage features and add ``episode_terminated_early`` + ``eef_net_disp_m``."""
    bundles = extract_all_stage_features(run, stages)
    max_steps_cfg = int(run.run_meta.get("max_steps") or 2000)
    ep_steps_exec = int(run.outcome.get("steps_executed") or len(run.steps) or 0)
    any_term = any(
        c.terminated_flag
        or c.error_code == "terminated"
        or (isinstance(c.outputs, dict) and c.outputs.get("status") == "terminated")
        for c in run.top_calls
    )
    terminated_early = 1 if (any_term and 0 < ep_steps_exec < max_steps_cfg) else 0

    # Calibrate empty_jaw_stop accurately for thin-walled objects (e.g., 3-4 mm bowl/mug rims have
    # jaw width ~0.040-0.068, whereas true empty actuator stop in Panda/LIBERO is ~0.0125!).
    calibrated_empty_stop = 0.024
    for sid, b in bundles.items():
        b.metrics["empty_jaw_stop"] = calibrated_empty_stop
        b.metrics["empty_jaw_floor"] = calibrated_empty_stop
        pcj = b.metrics.get("post_close_jaw")
        jaw_margin = round(float(pcj) - calibrated_empty_stop, 4) if isinstance(pcj, (int, float)) else None
        b.metrics["jaw_width_above_empty_stop"] = jaw_margin
        b.metrics["grip_clearance_above_floor"] = jaw_margin
        b.metrics["episode_terminated_early"] = terminated_early
        # Compute total EEF displacement across all motion calls in this stage (for push-close & transport!)
        calls = [run.top_calls[i] for i in next(s.matched_call_indices for s in stages if s.stage_id == sid)]
        total_disp = sum(
            float(c.step_slice.eef_displacement_m)
            for c in calls
            if c.step_slice is not None
        )
        b.metrics["stage_total_eef_disp_m"] = round(total_disp, 4)
    return bundles


def _continuous_atomic_margin(
    node: ast.AST,
    metrics: dict[str, float | int | None],
) -> tuple[bool, float]:
    """Compute smooth continuous margin in [0.0, 1.0] (or negative excess in [-0.5, 0.0) when violated)."""
    if isinstance(node, ast.Compare) and len(node.ops) == 1 and len(node.comparators) == 1:
        op = node.ops[0]
        if isinstance(op, (ast.Is, ast.IsNot)):
            ok = bool(SafePredicateExprEvaluator._eval_node(node, metrics))
            return ok, (0.95 if ok else -0.25)
        lhs = float(SafePredicateExprEvaluator._eval_node(node.left, metrics))
        rhs = float(SafePredicateExprEvaluator._eval_node(node.comparators[0], metrics))
        scale = max(abs(rhs), 0.015)
        if isinstance(op, (ast.LtE, ast.Lt)):
            passed = (lhs <= rhs) if isinstance(op, ast.LtE) else (lhs < rhs)
            if passed:
                ratio = max(0.0, min(1.0, (rhs - lhs) / scale))
                return True, round(0.55 + 0.45 * ratio, 4)
            excess = min(0.50, (lhs - rhs) / scale)
            return False, round(-excess, 4)
        if isinstance(op, (ast.GtE, ast.Gt)):
            passed = (lhs >= rhs) if isinstance(op, ast.GtE) else (lhs > rhs)
            if passed:
                ratio = max(0.0, min(1.0, (lhs - rhs) / scale))
                return True, round(0.55 + 0.45 * ratio, 4)
            excess = min(0.50, (rhs - lhs) / scale)
            return False, round(-excess, 4)
        if isinstance(op, ast.Eq):
            ok = lhs == rhs
            return ok, (0.95 if ok else -0.30)
    if isinstance(node, ast.BoolOp) and isinstance(node.op, ast.And):
        margins: list[float] = []
        for v in node.values:
            ok, m = _continuous_atomic_margin(v, metrics)
            if not ok:
                return False, m
            margins.append(m)
        return True, min(margins) if margins else 0.90
    if isinstance(node, ast.BoolOp) and isinstance(node.op, ast.Or):
        best_fail = -0.50
        last_none: _NoneMetricError | None = None
        for v in node.values:
            try:
                ok, m = _continuous_atomic_margin(v, metrics)
                if ok:
                    return True, m
                best_fail = max(best_fail, m)
            except _NoneMetricError as ne:
                last_none = ne
        if last_none is not None:
            raise last_none
        return False, best_fail

    ok = bool(SafePredicateExprEvaluator._eval_node(node, metrics))
    return ok, (0.90 if ok else -0.25)


def evaluate_continuous_predicate(
    pass_expr: str,
    metrics: dict[str, float | int | None],
    warn_expr: str = "",
) -> tuple[str, float, str]:
    """Evaluate predicate into ``(status, signed_or_unit_margin, explanation)`` with continuous gradient."""
    try:
        tree = ast.parse(pass_expr.strip(), mode="eval")
        passed, cont_m = _continuous_atomic_margin(tree.body, metrics)
    except _NoneMetricError as miss:
        return "UNOBSERVABLE", 0.50, f"metric '{miss}' is None in this stage"
    except Exception as exc:
        return "UNOBSERVABLE", 0.50, f"predicate skipped ({exc})"

    referenced: list[str] = []
    for sub in ast.walk(tree):
        if isinstance(sub, ast.Name) and sub.id in metrics and sub.id not in referenced:
            referenced.append(sub.id)
    kv_str = ", ".join(f"{k}={metrics[k]}" for k in referenced)

    if not passed:
        # Encode excess violation severity in margin as negative [-0.5, 0.0] -> mapped cleanly by _stage_cont_dev
        return "VIOLATED", max(-0.50, min(0.0, cont_m)), f"failed `{pass_expr}` [{kv_str}]"

    if warn_expr and warn_expr.strip():
        try:
            w_tree = ast.parse(warn_expr.strip(), mode="eval")
            warned, warn_m = _continuous_atomic_margin(w_tree.body, metrics)
            if warned:
                # Continuous marginal safety margin in [0.04, 0.24] proportional to how deep inside warning band
                marg_val = round(max(0.04, min(0.24, 0.28 * (1.0 - warn_m))), 4)
                return "MARGINAL", marg_val, f"low safety margin `{warn_expr}` (m={marg_val:.3f}) [{kv_str}]"
        except Exception:
            pass

    return "SAT", round(max(0.26, min(1.0, cont_m)), 4), f"satisfied `{pass_expr}` (m={cont_m:.3f}) [{kv_str}]"


def compute_calibrated_deviation(preds: list[PredicateResult], execution_state: str) -> float:
    """Compute smooth calibrated deviation $D(s) \in [0.0, 1.5]$ from multimodal predicate margins."""
    if execution_state == "NOT_REACHED":
        return 1.0
    obs = [p for p in preds if p.status != "UNOBSERVABLE"]
    if not obs:
        return 0.05

    decisive_violated = [p for p in obs if p.decisive and p.status == "VIOLATED"]
    if decisive_violated:
        # Base 1.0 + excess severity from negative margin + soft deficit from other predicates
        worst_excess = max(abs(min(0.0, p.margin)) for p in decisive_violated)
        other_deficit = sum(1.0 - max(0.0, p.margin) for p in obs) / len(obs)
        return round(min(1.50, 1.0 + 0.60 * worst_excess + 0.20 * other_deficit), 4)

    # Non-violated stage: smooth weighted deficit in [0.0, 0.65]
    # SAT margins in [0.55, 1.0] -> D in [0.00, 0.12]; MARGINAL margins in [0.04, 0.24] -> D in [0.22, 0.48]
    deficits: list[float] = []
    for p in obs:
        unit_m = max(0.0, min(1.0, p.margin))
        if p.status == "MARGINAL":
            deficits.append(0.22 + 0.30 * (1.0 - unit_m / 0.25))
        elif p.status == "VIOLATED":  # non-decisive violation
            deficits.append(0.55)
        else:
            deficits.append(0.18 * (1.0 - unit_m))
    return round(min(0.75, max(deficits) * 0.75 + (sum(deficits) / len(deficits)) * 0.25), 4)


def _aggregate_4state(preds: list[PredicateResult]) -> str:
    if not preds:
        return "SAT"
    if any(p.status == "VIOLATED" and p.decisive for p in preds):
        return "VIOLATED"
    if all(p.status == "UNOBSERVABLE" for p in preds):
        return "UNOBSERVABLE"
    if any(p.status in ("MARGINAL", "VIOLATED") for p in preds):
        return "MARGINAL"
    return "SAT"


LONG_HORIZON_VOCAB_DOC = """Available public StageMetrics variables (per stage; values may be None if not applicable):
- reached (0|1): 1 if >=1 public API call in this stage executed.
- downstream_reached (0|1): 1 if the next stage executed >=1 call (or this is the final stage); 0 if candidate gate/early return aborted before the next stage!
- episode_terminated_early (0|1): 1 if the environment already satisfied its goal predicate and terminated early during/before this stage! ALWAYS exempt stroke-completion thresholds with `episode_terminated_early == 1 or ...`!
- seg_calls (int), seg_nonempty_calls (int), seg_masks_total (int), seg_top_score (float|None).
- logged_min_xy_span_m (float|None, meters), logged_max_xy_span_m (float|None, meters).
- motion_calls (int), stage_total_eef_disp_m (float, meters: total EEF displacement across motions in this stage).
- last_pos_err_m (float|None, meters), last_tol_m (float|None, meters), pos_err_to_tol_ratio (float|None).
- empty_jaw_stop (float, =0.024): normalized horizontal finger jaw aperture width below which the two gripper pads are touching empty air (~0.0125). NOTE: This is HORIZONTAL JAW APERTURE WIDTH, NEVER vertical Z height above the table!
- close_calls (int), open_calls (int), post_close_jaw (float|None), jaw_width_above_empty_stop (float|None: `post_close_jaw - empty_jaw_stop`, > 0 means an object wall/bar is held between the fingers; only set when stage exits with closed gripper).
- closed_move_count (int), closed_move_final_jaw (float|None), closed_move_max_jaw_drop (float|None), closed_move_eef_travel_m (float|None, meters), logged_target_stroke_m (float|None, meters).

CALIBRATED CONTRACT GUIDELINES FOR MULTI-SUBGOAL LONG-HORIZON TASKS:
- Emit `goal` (concise semantic subgoal), `precondition` (what upstream physical/data state this stage assumes), and 1-2 `completion` + 1-2 `readiness` predicates per stage.
- IMPORTANT CONTROLLER CALIBRATION: In impedance/OSC Cartesian control (`move_to_pose`), steady-state residuals of `0.020–0.055 m` (especially during in-place wrist orientation changes or compliant contact) are completely normal! NEVER set `decisive: true` `VIOLATED` thresholds tighter than `0.065` on `last_pos_err_m`; use `warn_expr` (`last_pos_err_m > 0.040` -> `MARGINAL`) for moderate tracking residuals so wrist reorientation never masks real grasp/manipulation failures!
- CRITICAL GRASP vs PUSH-BLADE DISTINCTION:
  * Only check `jaw_width_above_empty_stop > 0.0` or `closed_move_final_jaw > empty_jaw_stop` on stages that **grasp, lift, carry, or pull** an object/handle!
  * On **push-close** stages (e.g., closing a drawer or cabinet door where the robot intentionally closes empty fingers into a rigid push blade, `jaw ≈ 0.012`), NEVER require `jaw > empty_jaw_stop` or `jaw_width_above_empty_stop > 0`! Instead check `episode_terminated_early == 1 or stage_total_eef_disp_m >= 0.05` AND attach a `vlm_question` (`keyframe_pair`: `"first_last"` or `"stage_before_after"`) verifying visually whether the drawer/door is **completely closed flush**!
- `completion` checks coarse subgoal completion at stage exit:
  * `perceive`: `seg_calls == 0 or seg_nonempty_calls >= 1`
  * `approach`: `motion_calls == 0 or last_pos_err_m is None or last_pos_err_m <= 0.065`
  * `acquire` (object/handle grasp only): `close_calls == 0 or jaw_width_above_empty_stop is None or jaw_width_above_empty_stop > 0.0`
  * `manipulate`: `episode_terminated_early == 1 or stage_total_eef_disp_m >= 0.03` (add `closed_move_count == 0 or closed_move_final_jaw is None or closed_move_final_jaw > empty_jaw_stop` ONLY for pull/carry stages, NEVER for push-close stages!)
- `readiness` checks safety margin handed off to the NEXT stage (`downstream_reached == 1`, servo margin `last_pos_err_m is None or last_pos_err_m <= 0.065` with `warn_expr`: `last_pos_err_m > 0.040`, grip margin `warn_expr`: `jaw_width_above_empty_stop < 0.015` on grasp stages only).
- Include `vlm_question` (`keyframe_pair`: `"stage_before_after"` or `"first_last"`) on major physical subgoal completion stages (up to 3 `vlm_question`s across a 3-subgoal program: e.g. Subgoal 1 grasp/open, Subgoal 2 placement inside container, Subgoal 3 container completely flush closed!)."""


class CalibratedLongContractEngine:
    """Zero-shot synthesis, calibrated multimodal deviation evaluation, and CEGAR escape synthesis."""

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend
        self._spec_cache: dict[str, dict[str, dict[str, Any]]] = {}

    def synthesize_stage_contracts(
        self,
        *,
        task_language: str,
        stages: list[PlannedStage],
        program_source: str,
    ) -> dict[str, dict[str, Any]]:
        prog_sha = hashlib.sha256(program_source.encode("utf-8")).hexdigest()[:16]
        if prog_sha in self._spec_cache:
            return self._spec_cache[prog_sha]

        blocks: list[str] = []
        for st in stages:
            snippet = extract_stage_code_snippet(program_source, st, max_lines=28)
            blocks.append(
                f"STAGE_ID: {st.stage_id} | PHASE: {st.phase} | LINES: {st.primary_line_span[0]}-{st.primary_line_span[1]} "
                f"| APIS: {st.expected_apis} | DATAFLOW_IN: {st.dataflow_in}\n"
                f"```python\n{snippet}\n```"
            )

        sys_prompt = (
            "You are a Long-Horizon Embodied Robotics Verification Architect. Prior to execution, "
            "specify structured stage definitions (Goal, Precondition, Completion predicates, Readiness predicates) "
            "using ONLY the documented StageMetrics variables."
        )
        user_prompt = (
            f"ROLE: LONG_HORIZON_CONTRACT_SYNTHESIS\n"
            f"TASK_INSTRUCTION: {task_language}\n\n"
            f"{LONG_HORIZON_VOCAB_DOC}\n\n"
            f"PROGRAM STAGES ({len(stages)} stages):\n" + "\n\n".join(blocks) + "\n\n"
            "Return strict JSON:\n"
            '{"stages": [{"stage_id": "S1_...", "goal": "...", "precondition": "...", "predicates": ['
            '{"pred_id": "...", "contract_kind": "completion|readiness", "decisive": true, '
            '"metric_expr": "...", "warn_expr": "", "vlm_question": "", "keyframe_pair": "", "description": "..."}]}]}'
        )

        parsed = self.backend.complete_json(
            role_tag=f"lh_synth_{prog_sha}",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=None,
        )

        out_map: dict[str, dict[str, Any]] = {
            st.stage_id: {
                "goal": f"{st.phase} subgoal",
                "precondition": "initial scene ready" if st.index == 0 else f"{stages[st.index - 1].stage_id}.Readiness == SAT",
                "specs": [],
            }
            for st in stages
        }
        for entry in (parsed.get("stages", []) if isinstance(parsed, dict) else []):
            if not isinstance(entry, dict):
                continue
            sid = str(entry.get("stage_id", ""))
            if sid not in out_map:
                continue
            out_map[sid]["goal"] = str(entry.get("goal") or out_map[sid]["goal"])
            out_map[sid]["precondition"] = str(entry.get("precondition") or out_map[sid]["precondition"])
            for p in entry.get("predicates", []):
                if not isinstance(p, dict):
                    continue
                kind = "readiness" if str(p.get("contract_kind", "")).lower() == "readiness" else "completion"
                out_map[sid]["specs"].append(
                    SynthesizedPredicateSpec(
                        pred_id=str(p.get("pred_id") or f"{sid}_pred"),
                        stage_id=sid,
                        contract_kind=kind,
                        decisive=bool(p.get("decisive", True)),
                        metric_expr=str(p.get("metric_expr") or "").strip(),
                        warn_expr=str(p.get("warn_expr") or "").strip(),
                        vlm_question=str(p.get("vlm_question") or "").strip(),
                        keyframe_pair=str(p.get("keyframe_pair") or "").strip(),
                        description=str(p.get("description") or ""),
                    )
                )

        self._spec_cache[prog_sha] = out_map
        return out_map

    def _run_calibrated_vqa(
        self,
        *,
        task_language: str,
        spec: SynthesizedPredicateSpec,
        feat: StageFeatureBundle,
        early_terminated: bool,
    ) -> PredicateResult:
        if early_terminated:
            return PredicateResult(
                pred_id=spec.pred_id,
                contract_kind=spec.contract_kind,
                decisive=spec.decisive,
                status="SAT",
                margin=0.95,
                channel="calibrated_vlm",
                evidence_summary="environment goal predicate already terminated episode on success",
            )

        vis = feat.visuals
        if feat.phase == "perceive":
            raw_imgs = [vis.stage_before_png, *(vis.stage_overlay_pngs[-1:] or [vis.stage_after_png])]
        elif spec.keyframe_pair == "stage_before_after":
            raw_imgs = [vis.stage_before_png, vis.stage_after_png]
        else:
            raw_imgs = [vis.episode_first_png, vis.episode_last_png]
        imgs: list[Path] = []
        for p in raw_imgs:
            if p is not None and p not in imgs:
                imgs.append(p)

        if not imgs:
            return PredicateResult(
                pred_id=spec.pred_id,
                contract_kind=spec.contract_kind,
                decisive=spec.decisive,
                status="UNOBSERVABLE",
                margin=0.50,
                channel="calibrated_vlm",
                evidence_summary="no camera keyframes available",
            )

        sys_prompt = (
            "You are a Calibrated Robotics Visual State Verifier. Inspect the before/after camera frames "
            "and score three discrete observables objectively without guessing."
        )
        user_prompt = (
            f"ROLE: CALIBRATED_VLM_CHECK\n"
            f"TASK_INSTRUCTION: {task_language}\n"
            f"STAGE: {feat.stage_id} ({feat.phase})\n"
            f"QUESTION: {spec.vlm_question}\n\n"
            "Output strict JSON with discrete calibrated values:\n"
            '{"target_identity_match": 1.0 | 0.0, "subgoal_progress": 1.0 | 0.5 | 0.0, '
            '"occlusion_visibility": 1.0 | 0.5 | 0.0, "evidence": "concise visual observation"}'
        )
        ans = self.backend.complete_json(
            role_tag=f"cal_vqa_{feat.stage_id}",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=imgs,
        )
        id_match = float(ans.get("target_identity_match", 1.0))
        prog = float(ans.get("subgoal_progress", 0.5))
        vis_w = float(ans.get("occlusion_visibility", 1.0))
        ev = str(ans.get("evidence") or "visual check")

        # Deterministic semantic-occlusion calibration (zero raw float hallucination!)
        if id_match < 0.5:
            status, margin = "VIOLATED", -0.35
        elif vis_w <= 0.1:
            status, margin = "UNOBSERVABLE", 0.50
        elif prog >= 0.85:
            status, margin = "SAT", (0.90 if vis_w >= 0.8 else 0.72)
        elif prog >= 0.40:
            # Partial progress or rim/cavity occlusion -> MARGINAL rather than false-positive VIOLATED!
            status, margin = ("MARGINAL", 0.18) if vis_w < 0.8 else ("MARGINAL", 0.12)
        else:
            status, margin = "VIOLATED", -0.25

        return PredicateResult(
            pred_id=spec.pred_id,
            contract_kind=spec.contract_kind,
            decisive=spec.decisive,
            status=status,
            margin=margin,
            channel="calibrated_vlm",
            evidence_summary=f"[id={id_match:.1f}, prog={prog:.1f}, vis={vis_w:.1f}] {ev}",
        )

    def evaluate_episode(
        self,
        *,
        run: LoadedRun,
        stages: list[PlannedStage],
        features: dict[str, StageFeatureBundle],
        contract_map: dict[str, dict[str, Any]],
        enable_vlm: bool = True,
    ) -> dict[str, StructuredStageContractEval]:
        evals: dict[str, StructuredStageContractEval] = {}
        task_succeeded_early = bool(
            run.outcome.get("task_success")
            and any(features[s.stage_id].metrics.get("episode_terminated_early") == 1 for s in stages)
        )
        term_call_order = next(
            (
                c.call_order
                for c in run.top_calls
                if c.terminated_flag
                or c.error_code == "terminated"
                or (isinstance(c.outputs, dict) and c.outputs.get("status") == "terminated")
            ),
            None,
        )
        if task_succeeded_early and term_call_order is None:
            phys_orders = [
                c.call_order
                for st_it in stages
                for ci in st_it.matched_call_indices
                for c in (run.top_calls[ci],)
                if c.name in ("close_gripper", "open_gripper") or c.step_slice is not None
            ]
            if phys_orders:
                term_call_order = phys_orders[-1]
        nav_stage_indices = [
            s.index
            for s in stages
            if s.execution_state == "EXECUTED"
            and any(run.top_calls[ci].name == "navigate_to_pose" for ci in s.matched_call_indices)
        ]
        first_nav_idx = nav_stage_indices[0] if nav_stage_indices else None
        post_nav_localized = bool(
            first_nav_idx is not None
            and any(
                s.index > first_nav_idx
                and s.phase == "perceive"
                and (features[s.stage_id].metrics.get("pc_nonempty_calls") or 0) >= 1
                for s in stages
            )
        )

        for st in stages:
            feat = features[st.stage_id]
            meta = contract_map.get(st.stage_id, {})
            goal = str(meta.get("goal") or f"{st.phase} subgoal")
            pre = str(meta.get("precondition") or "upstream stage ready")
            specs: list[SynthesizedPredicateSpec] = meta.get("specs", [])
            any_later_executed = any(s.execution_state == "EXECUTED" for s in stages[st.index + 1 :])

            if st.execution_state == "NOT_REACHED":
                exempt_not_reached = bool(any_later_executed or task_succeeded_early)
                unreached_dev = 0.0 if exempt_not_reached else 1.0
                unreached_note = (
                    "exempt: optional branch bypassed while downstream stages executed"
                    if any_later_executed
                    else (
                        "exempt: episode already succeeded before fallback/cleanup stage"
                        if task_succeeded_early
                        else "stage was never reached (0 public API calls)"
                    )
                )
                evals[st.stage_id] = StructuredStageContractEval(
                    stage_id=st.stage_id,
                    phase=st.phase,
                    goal=goal,
                    precondition=pre,
                    completion_status="UNOBSERVABLE",
                    readiness_status="UNOBSERVABLE",
                    execution_state="NOT_REACHED",
                    completion_deviation=unreached_dev,
                    readiness_deviation=unreached_dev,
                    deviation_score=unreached_dev,
                    predicates=[
                        PredicateResult(
                            pred_id=f"{st.stage_id}_reached",
                            contract_kind="completion",
                            decisive=not exempt_not_reached,
                            status="UNOBSERVABLE",
                            margin=0.95 if exempt_not_reached else 0.0,
                            channel="trace_trajectory",
                            evidence_summary=unreached_note,
                        )
                    ],
                )
                continue

            preds: list[PredicateResult] = []
            early_term = bool(feat.metrics.get("episode_terminated_early") == 1)
            post_goal_cleanup = bool(
                task_succeeded_early
                and term_call_order is not None
                and st.matched_call_indices
                and any(run.top_calls[ci].call_order >= term_call_order for ci in st.matched_call_indices)
            )
            mobile_scout_exempt = bool(
                st.index == 0
                and st.phase == "perceive"
                and first_nav_idx is not None
                and first_nav_idx > st.index
                and post_nav_localized
            )
            for sp in specs:
                if sp.metric_expr:
                    st_code, m_val, expl = evaluate_continuous_predicate(
                        sp.metric_expr, feat.metrics, sp.warn_expr
                    )
                    if post_goal_cleanup and st_code in ("VIOLATED", "MARGINAL"):
                        st_code, m_val = "SAT", 0.95
                        expl = f"exempt post-goal cleanup after task_succeeded ({expl})"
                    elif mobile_scout_exempt and st_code == "VIOLATED":
                        st_code, m_val = "SAT", 0.85
                        expl = f"exempt initial FOV scout prior to mobile search ({expl})"
                    preds.append(
                        PredicateResult(
                            pred_id=sp.pred_id,
                            contract_kind=sp.contract_kind,
                            decisive=sp.decisive,
                            status=st_code,
                            margin=m_val,
                            channel="calibrated_metric",
                            evidence_summary=expl,
                        )
                    )
                if sp.vlm_question and enable_vlm:
                    vqa_res = self._run_calibrated_vqa(
                        task_language=run.task_language,
                        spec=sp,
                        feat=feat,
                        early_terminated=early_term,
                    )
                    if mobile_scout_exempt and vqa_res.status == "VIOLATED":
                        vqa_res = PredicateResult(
                            pred_id=vqa_res.pred_id,
                            contract_kind=vqa_res.contract_kind,
                            decisive=vqa_res.decisive,
                            status="SAT",
                            margin=0.85,
                            channel=vqa_res.channel,
                            evidence_summary=(
                                "exempt initial FOV scout: target outside reset view and localized after "
                                f"mobile search | {vqa_res.evidence_summary}"
                            ),
                        )
                    preds.append(vqa_res)

            c_preds = [p for p in preds if p.contract_kind == "completion"]
            r_preds = [p for p in preds if p.contract_kind == "readiness"]
            c_dev = compute_calibrated_deviation(c_preds, st.execution_state) if c_preds else 0.02
            r_dev = compute_calibrated_deviation(r_preds, st.execution_state) if r_preds else 0.02
            tot_dev = compute_calibrated_deviation(preds, st.execution_state)

            evals[st.stage_id] = StructuredStageContractEval(
                stage_id=st.stage_id,
                phase=st.phase,
                goal=goal,
                precondition=pre,
                completion_status=_aggregate_4state(c_preds),
                readiness_status=_aggregate_4state(r_preds),
                execution_state=st.execution_state,
                completion_deviation=c_dev,
                readiness_deviation=r_dev,
                deviation_score=tot_dev,
                predicates=preds,
            )
        return evals

    def synthesize_escape_predicate(
        self,
        *,
        run: LoadedRun,
        stages: list[PlannedStage],
        features: dict[str, StageFeatureBundle],
        evals: dict[str, StructuredStageContractEval],
    ) -> PredicateResult | None:
        metrics_table = {
            st.stage_id: {k: v for k, v in features[st.stage_id].metrics.items() if v is not None}
            for st in stages
        }
        prog_excerpt = json.dumps(run.program_result, default=str)[:1500]
        vis0 = features[stages[0].stage_id].visuals
        imgs = [p for p in [vis0.episode_first_png, vis0.episode_last_png] if p is not None]

        sys_prompt = (
            "You are a CEGAR Contract Escape Refiner for multi-stage manipulation. All stage Completion "
            "contracts evaluated SAT, yet the episode failed task_success on this training seed. Identify which "
            "stage's incomplete physical effect escaped the contracts (e.g., drawer not pulled open wide enough "
            "for bowl entry, bowl perched on rim blocking drawer closure, or drawer push incomplete) and emit ONE predicate."
        )
        user_prompt = (
            f"ROLE: CONTRACT_ESCAPE_SYNTHESIS\n"
            f"TASK_INSTRUCTION: {run.task_language}\n"
            f"{LONG_HORIZON_VOCAB_DOC}\n\n"
            f"STAGE_METRICS:\n{json.dumps(metrics_table, indent=2)}\n\n"
            f"PROGRAM_RESULT_EXCERPT:\n{prog_excerpt}\n\n"
            "Output strict JSON:\n"
            '{"target_stage_id": "S...", "pred_id": "escape_...", "metric_expr": "...", "rationale": "..."}'
        )
        ans = self.backend.complete_json(
            role_tag="lh_escape",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=imgs,
        )
        if not isinstance(ans, dict):
            return None
        tsid = str(ans.get("target_stage_id") or stages[-1].stage_id)
        if tsid not in evals:
            tsid = stages[-1].stage_id
        rationale = str(ans.get("rationale") or "unmodeled physical condition escaped stage contracts")
        expr = str(ans.get("metric_expr") or "").strip()
        if expr:
            st_code, m_val, expl = evaluate_continuous_predicate(expr, features[tsid].metrics)
        else:
            st_code, m_val, expl = "VIOLATED", -0.35, rationale
        if st_code != "VIOLATED":
            st_code, m_val = "VIOLATED", -0.30
            expl = f"{rationale} ({expl})"

        pred = PredicateResult(
            pred_id=str(ans.get("pred_id") or "escape_refined"),
            contract_kind="completion",
            decisive=True,
            status=st_code,
            margin=m_val,
            channel="cegar_escape",
            evidence_summary=f"[CEGAR Escape Contract] {rationale} -> {expl}",
        )
        ev_obj = evals[tsid]
        ev_obj.predicates.append(pred)
        ev_obj.completion_status = "VIOLATED"
        ev_obj.completion_deviation = compute_calibrated_deviation(
            [p for p in ev_obj.predicates if p.contract_kind == "completion"], ev_obj.execution_state
        )
        ev_obj.deviation_score = compute_calibrated_deviation(ev_obj.predicates, ev_obj.execution_state)
        return pred
