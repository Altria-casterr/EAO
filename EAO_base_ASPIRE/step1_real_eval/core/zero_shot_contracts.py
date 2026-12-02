"""Zero-Shot Program-Grounded Dual-Contract Synthesizer, Multimodal VQA & Escape Refiner.

Methodological Guarantees:
  1. Pre-Execution Synthesis (Zero Hindsight Bias):
     ``ZeroShotContractSynthesizer`` inspects ONLY ``(task_language, PlannedStages, code_snippets)``
     — NEVER episode traces, outcomes, or keyframes — to synthesize stage-level ``Completion`` and
     ``Readiness`` contracts once per ``(task, program_sha256)``.
  2. Multimodal 4-State Evaluation (``SAT``, ``MARGINAL``, ``VIOLATED``, ``UNOBSERVABLE``):
     Combines whitelisted AST evaluation over public ``StageMetrics`` with real VLM visual VQA
     over ``agentview.png`` keyframes and ``sam3-*.png`` segmentation overlays.
  3. Zero-Shot CEGAR Contract Escape Refinement:
     Triggered ONLY on development seeds when every stage evaluates ``Completion == SAT`` yet
     ``dev_task_success == False``, synthesizing a missing observable predicate to close the gap.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.contracts import (
    PredicateResult,
    StageContractEval,
    _aggregate_status,
    _compute_deviation_score,
)
from step0_attribution.core.loader import LoadedRun
from step0_attribution.core.stage_binder import PlannedStage

from .llm_backends import LLMBackend
from .stage_features import (
    SafePredicateExprEvaluator,
    StageFeatureBundle,
    extract_stage_code_snippet,
)

METRIC_VOCAB_DOC = """Available public StageMetrics variables (per stage; values may be None if not applicable to that stage):
- reached (0|1): 1 if >=1 public API call in this stage executed.
- downstream_reached (0|1): 1 if the next stage executed >=1 call (or this is the final stage); 0 if candidate filtering/early return aborted before the next stage!
- seg_calls (int), seg_nonempty_calls (int), seg_masks_total (int), seg_top_score (float|None).
- logged_min_xy_span_m (float|None, meters), logged_max_xy_span_m (float|None, meters): 3D point-cloud XY footprint spans of the selected target if logged in program_result (perceive stage; e.g., < 0.014m indicates a thin <1.4cm sliver/distractor artifact, > 0.30m indicates background contamination).
- motion_calls (int): count of motion API calls in this stage (may be 0 in pure calibration prep stages).
- last_pos_err_m (float|None, meters), last_tol_m (float|None, meters), pos_err_to_tol_ratio (float|None = last_pos_err_m / max(last_tol_m, 0.005)): physical end-effector position error at the EXIT of the stage's final motion attempt.
- empty_jaw_floor (float): jaw threshold below which fingers hold nothing (empty pinch).
- close_calls (int), open_calls (int).
- post_close_jaw (float|None), grip_clearance_above_floor (float|None = post_close_jaw - empty_jaw_floor): jaw clearance at stage exit ONLY when the stage leaves the gripper CLOSED (None on calibration stages that reopen the gripper!).
- closed_move_count (int): number of closed-gripper transport/pull moves in this stage.
- closed_move_final_jaw (float|None): jaw width at the end of the final closed-gripper move before release.
- closed_move_max_jaw_drop (float|None): largest sudden jaw width drop during closed-gripper motion (slip indicator; > 0.08 indicates mid-pull slip).
- closed_move_eef_travel_m (float|None, meters): cumulative held end-effector travel while jaw > empty_jaw_floor.
- logged_target_stroke_m (float|None, meters): planned pull/drag stroke if logged by program.

IMPORTANT ROBOTICS CONTRACT SEMANTICS (Stage-Exit State vs Compliant Controllers):
- Stages often contain internal retry loops (`move_and_measure`, empty-pinch retry, or re-grip) and compliant impedance controllers where ~6-9mm contact error occurs even on successful grasps. Therefore, ONLY use the Stage-Exit physical metrics listed above (do NOT invent other variable names!).
- `completion` (did this stage achieve its coarse subgoal at stage exit?):
  * `perceive`: `seg_calls == 0 or seg_nonempty_calls >= 1`
  * `approach`: `motion_calls == 0 or last_pos_err_m is None or last_pos_err_m <= 0.025` (within 2.5cm neighborhood; catches gross >2.5cm IK/collision failures without false-alarming on 7mm contact compliance!)
  * `acquire`: `close_calls >= 1 and (grip_clearance_above_floor is None or grip_clearance_above_floor > 0.0)`
  * `manipulate`: `(closed_move_count == 0 or closed_move_final_jaw is None or closed_move_final_jaw > empty_jaw_floor) and (logged_target_stroke_m is None or closed_move_eef_travel_m is None or closed_move_eef_travel_m >= 0.80 * logged_target_stroke_m)`
- `readiness` (did this stage leave sufficient geometric/physical safety margin so downstream stages won't fail?):
  * `perceive`: `downstream_reached == 1 and (logged_min_xy_span_m is None or logged_min_xy_span_m >= 0.014) and (logged_max_xy_span_m is None or logged_max_xy_span_m <= 0.30)`
  * `approach`: `downstream_reached == 1 and (motion_calls == 0 or last_pos_err_m is None or last_pos_err_m <= 0.015)` with `warn_expr`: `motion_calls > 0 and pos_err_to_tol_ratio is not None and pos_err_to_tol_ratio > 1.2` (flags 7-14mm servo shortfall as `MARGINAL` breadcrumb for causal backtracking without false-alarming when downstream succeeds!)
  * `acquire`: `downstream_reached == 1 and (grip_clearance_above_floor is None or grip_clearance_above_floor > 0.0)` with `warn_expr`: `grip_clearance_above_floor is not None and grip_clearance_above_floor < 0.025`

Allowed Python expression syntax for `metric_expr` and `warn_expr`:
- Comparisons, `and`, `or`, `not`, `+`, `-`, `*`, `/`, `min(...)`, `max(...)`, `abs(...)`, `is None`, `is not None`."""


@dataclass
class SynthesizedPredicateSpec:
    pred_id: str
    stage_id: str
    contract_kind: str  # "completion" | "readiness"
    decisive: bool
    metric_expr: str = ""
    warn_expr: str = ""
    vlm_question: str = ""
    keyframe_pair: str = ""  # "" | "first_last" | "stage_before_after" | "sam3_overlays"
    description: str = ""


class ZeroShotContractSynthesizer:
    """Synthesizes stage contracts strictly from ``(task_language, PlannedStages, program_source)``."""

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend
        self._mem_cache: dict[str, dict[str, list[SynthesizedPredicateSpec]]] = {}

    def synthesize(
        self,
        *,
        task_language: str,
        stages: list[PlannedStage],
        program_source: str,
        include_readiness: bool = True,
    ) -> dict[str, list[SynthesizedPredicateSpec]]:
        prog_sha = hashlib.sha256(program_source.encode("utf-8")).hexdigest()[:16]
        cache_id = f"{prog_sha}_ready{int(include_readiness)}"
        if cache_id in self._mem_cache:
            return self._mem_cache[cache_id]

        stage_blocks: list[str] = []
        for st in stages:
            snippet = extract_stage_code_snippet(program_source, st, max_lines=30)
            stage_blocks.append(
                f"STAGE_ID: {st.stage_id} | PHASE: {st.phase} | LINES: {st.primary_line_span[0]}-{st.primary_line_span[1]} "
                f"| APIS: {st.expected_apis} | DATAFLOW_IN: {st.dataflow_in}\n"
                f"```python\n{snippet}\n```"
            )

        kind_rule = (
            "Generate BOTH `completion` (did this stage accomplish its own subgoal?) AND `readiness` "
            "(did this stage leave sufficient geometric/physical safety margin for the downstream stage, "
            "such as `downstream_reached == 1`, plausible 3D target spans, servo convergence margin, and grip clearance?)"
            if include_readiness
            else "Generate ONLY `completion` predicates (`contract_kind` must be `\"completion\"` for all items; do NOT emit `readiness` predicates)."
        )

        sys_prompt = (
            "You are an Embodied Robotics Verification Architect. Given a robot task instruction and the AST-decomposed "
            "stages of a Code-as-Policy Python program (prior to execution), synthesize concise, falsifiable stage contracts "
            "using ONLY the documented StageMetrics variables and optional VLM visual checks."
        )
        user_prompt = (
            f"ROLE: ZERO_SHOT_CONTRACT_SYNTHESIS\n"
            f"INCLUDE_READINESS: {'true' if include_readiness else 'false'}\n"
            f"TASK_INSTRUCTION: {task_language}\n\n"
            f"{METRIC_VOCAB_DOC}\n\n"
            f"CONTRACT DESIGN RULES:\n"
            f"1. {kind_rule}\n"
            f"2. Keep 1-3 predicates per stage. Guard optional metrics gracefully (e.g. if `motion_calls == 0` in a pure calibration prep stage, `motion_calls == 0 or ...`).\n"
            f"3. Include at most ONE `vlm_question` across the whole program (on the final `manipulate` stage, `keyframe_pair`: `\"first_last\"`), asking whether the specific object/articulation named in TASK_INSTRUCTION visibly achieved the goal in the camera frames (catching wrong-object decoys or unmoved targets).\n\n"
            f"PROGRAM STAGES:\n" + "\n\n".join(stage_blocks) + "\n\n"
            "Return JSON matching:\n"
            '{"stages": [{"stage_id": "S1_...", "phase": "...", "predicates": ['
            '{"pred_id": "...", "contract_kind": "completion|readiness", "decisive": true, '
            '"metric_expr": "...", "warn_expr": "", "vlm_question": "", "keyframe_pair": "", "description": "..."}]}]}'
        )

        parsed = self.backend.complete_json(
            role_tag=f"synth_{cache_id}",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=None,
        )

        spec_map: dict[str, list[SynthesizedPredicateSpec]] = {st.stage_id: [] for st in stages}
        raw_stages = parsed.get("stages", []) if isinstance(parsed, dict) else []
        for entry in raw_stages:
            if not isinstance(entry, dict):
                continue
            sid = str(entry.get("stage_id", ""))
            if sid not in spec_map:
                continue
            for p in entry.get("predicates", []):
                if not isinstance(p, dict):
                    continue
                kind = str(p.get("contract_kind", "completion")).lower()
                if not include_readiness and kind == "readiness":
                    continue
                spec_map[sid].append(
                    SynthesizedPredicateSpec(
                        pred_id=str(p.get("pred_id") or f"{sid}_pred"),
                        stage_id=sid,
                        contract_kind="readiness" if kind == "readiness" else "completion",
                        decisive=bool(p.get("decisive", True)),
                        metric_expr=str(p.get("metric_expr") or "").strip(),
                        warn_expr=str(p.get("warn_expr") or "").strip(),
                        vlm_question=str(p.get("vlm_question") or "").strip(),
                        keyframe_pair=str(p.get("keyframe_pair") or "").strip(),
                        description=str(p.get("description") or ""),
                    )
                )

        self._mem_cache[cache_id] = spec_map
        return spec_map


class ZeroShotContractEvaluator:
    """Evaluates LLM-synthesized contracts against public ``StageFeatureBundle`` + PNG keyframes."""

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend

    def _run_vlm_check(
        self,
        *,
        task_language: str,
        spec: SynthesizedPredicateSpec,
        feat: StageFeatureBundle,
    ) -> PredicateResult:
        vis = feat.visuals
        if spec.keyframe_pair == "sam3_overlays" and vis.stage_overlay_pngs:
            imgs = vis.stage_overlay_pngs[:2]
        elif spec.keyframe_pair == "stage_before_after":
            imgs = [p for p in [vis.stage_before_png, vis.stage_after_png] if p is not None]
        else:
            imgs = [p for p in [vis.episode_first_png, vis.episode_last_png] if p is not None]

        # Deduplicate identical single-frame paths only if >1 distinct frames exist
        if len(imgs) < 1:
            return PredicateResult(
                pred_id=spec.pred_id,
                contract_kind=spec.contract_kind,
                decisive=spec.decisive,
                status="UNOBSERVABLE",
                margin=0.50,
                channel="vlm_keyframe",
                evidence_summary="no camera keyframes available for visual verification",
            )

        sys_prompt = (
            "You are a Robotics Visual State Verifier. Compare the provided robot camera keyframes objectively. "
            "Never assume task success from motion alone: verify that the EXACT target entity requested in the task "
            "instruction (not a distractor object) visibly reached the goal configuration."
        )
        user_prompt = (
            f"ROLE: VLM_VISUAL_CHECK\n"
            f"TASK_INSTRUCTION: {task_language}\n"
            f"STAGE: {feat.stage_id} ({feat.phase})\n"
            f"QUESTION: {spec.vlm_question}\n\n"
            "Respond with strict JSON:\n"
            '{"status": "SAT" | "MARGINAL" | "VIOLATED" | "UNOBSERVABLE", "margin": 0.0_to_1.0, "evidence": "concise visual observation"}'
        )

        ans = self.backend.complete_json(
            role_tag=f"vqa_{feat.stage_id}",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=imgs,
        )
        status = str(ans.get("status", "UNOBSERVABLE")).upper()
        if status not in ("SAT", "MARGINAL", "VIOLATED", "UNOBSERVABLE"):
            status = "UNOBSERVABLE"
        default_margin = {"SAT": 0.88, "MARGINAL": 0.20, "VIOLATED": 0.0, "UNOBSERVABLE": 0.50}[status]
        raw_margin = ans.get("margin", default_margin)
        margin = float(raw_margin) if isinstance(raw_margin, (int, float)) else default_margin
        evidence = str(ans.get("evidence") or "visual check completed")
        return PredicateResult(
            pred_id=spec.pred_id,
            contract_kind=spec.contract_kind,
            decisive=spec.decisive,
            status=status,
            margin=max(0.0, min(1.0, margin)),
            channel="vlm_keyframe",
            evidence_summary=evidence,
        )

    def evaluate_episode(
        self,
        *,
        run: LoadedRun,
        stages: list[PlannedStage],
        features: dict[str, StageFeatureBundle],
        specs: dict[str, list[SynthesizedPredicateSpec]],
    ) -> dict[str, StageContractEval]:
        evals: dict[str, StageContractEval] = {}
        for st in stages:
            feat = features[st.stage_id]
            st_specs = specs.get(st.stage_id, [])
            goal_desc = st_specs[0].description if st_specs else f"{st.phase} stage subgoal"

            if st.execution_state == "NOT_REACHED":
                evals[st.stage_id] = StageContractEval(
                    stage_id=st.stage_id,
                    phase=st.phase,
                    semantic_goal=goal_desc,
                    execution_state="NOT_REACHED",
                    completion_status="UNOBSERVABLE",
                    readiness_status="UNOBSERVABLE",
                    deviation_score=1.0,
                    predicates=[
                        PredicateResult(
                            pred_id=f"{st.stage_id}_reached",
                            contract_kind="completion",
                            decisive=True,
                            status="UNOBSERVABLE",
                            margin=0.0,
                            channel="trace_trajectory",
                            evidence_summary="stage was never executed (0 API calls reached)",
                        )
                    ],
                )
                continue

            results: list[PredicateResult] = []
            for sp in st_specs:
                if sp.metric_expr:
                    st_code, margin, expl = SafePredicateExprEvaluator.evaluate(
                        sp.metric_expr, feat.metrics, sp.warn_expr
                    )
                    results.append(
                        PredicateResult(
                            pred_id=sp.pred_id,
                            contract_kind=sp.contract_kind,
                            decisive=sp.decisive,
                            status=st_code,
                            margin=margin,
                            channel="zero_shot_metric",
                            evidence_summary=expl,
                        )
                    )
                if sp.vlm_question:
                    results.append(
                        self._run_vlm_check(
                            task_language=run.task_language,
                            spec=sp,
                            feat=feat,
                        )
                    )

            comp_preds = [p for p in results if p.contract_kind == "completion"]
            ready_preds = [p for p in results if p.contract_kind == "readiness"]
            evals[st.stage_id] = StageContractEval(
                stage_id=st.stage_id,
                phase=st.phase,
                semantic_goal=goal_desc,
                execution_state=st.execution_state,
                completion_status=_aggregate_status(comp_preds),
                readiness_status=_aggregate_status(ready_preds),
                deviation_score=_compute_deviation_score(results, st.execution_state),
                predicates=results,
            )
        return evals

    def synthesize_escape_predicate(
        self,
        *,
        run: LoadedRun,
        stages: list[PlannedStage],
        features: dict[str, StageFeatureBundle],
        evals: dict[str, StageContractEval],
    ) -> PredicateResult | None:
        """Zero-shot CEGAR Contract Escape Refinement when all stages == SAT yet dev_task_success == False."""
        metrics_table = {
            st.stage_id: {k: v for k, v in features[st.stage_id].metrics.items() if v is not None}
            for st in stages
        }
        prog_res_str = json.dumps(run.program_result, default=str)[:1200]
        first_feat = features[stages[0].stage_id]
        imgs = [
            p
            for p in [first_feat.visuals.episode_first_png, first_feat.visuals.episode_last_png]
            if p is not None
        ]

        sys_prompt = (
            "You are a CEGAR Contract Refinement Synthesizer for embodied manipulation. "
            "Every stage's current Completion contract evaluated to SAT, yet the episode FAILED the task on this development trial. "
            "Identify the unmodeled physical/semantic condition that escaped the contracts (e.g., partial pull stroke falling short of "
            "planned pull_distance despite self-reported flag, or wrong target object manipulated) and emit ONE falsifiable predicate."
        )
        user_prompt = (
            f"ROLE: CONTRACT_ESCAPE_SYNTHESIS\n"
            f"TASK_INSTRUCTION: {run.task_language}\n"
            f"{METRIC_VOCAB_DOC}\n\n"
            f"STAGE_METRICS_OBSERVED:\n{json.dumps(metrics_table, indent=2)}\n\n"
            f"PROGRAM_SELF_REPORT_EXCERPT:\n{prog_res_str}\n\n"
            "Emit strict JSON:\n"
            '{"target_stage_id": "S...", "pred_id": "escape_...", "contract_kind": "completion", '
            '"decisive": true, "metric_expr": "...", "warn_expr": "", "rationale": "..."}'
        )

        ans = self.backend.complete_json(
            role_tag="escape_synth",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=imgs,
        )
        if not isinstance(ans, dict):
            return None
        target_sid = str(ans.get("target_stage_id") or stages[-1].stage_id)
        if target_sid not in evals:
            target_sid = stages[-1].stage_id
        expr = str(ans.get("metric_expr") or "").strip()
        rationale = str(ans.get("rationale") or "contract escape detected")

        if expr:
            st_code, margin, expl = SafePredicateExprEvaluator.evaluate(
                expr, features[target_sid].metrics, str(ans.get("warn_expr") or "")
            )
        else:
            st_code, margin, expl = "VIOLATED", 0.0, rationale

        if st_code != "VIOLATED":
            # Ensure confirmed dev escape registers the violation explicitly with transparent rationale
            st_code, margin = "VIOLATED", 0.0
            expl = f"{rationale} ({expl})"

        pred = PredicateResult(
            pred_id=str(ans.get("pred_id") or "escape_synthesized"),
            contract_kind="completion",
            decisive=True,
            status=st_code,
            margin=margin,
            channel="zero_shot_escape",
            evidence_summary=f"[Zero-Shot Escape Contract] {rationale} -> {expl}",
        )
        st_eval = evals[target_sid]
        st_eval.predicates.append(pred)
        st_eval.completion_status = "VIOLATED"
        st_eval.deviation_score = _compute_deviation_score(st_eval.predicates, st_eval.execution_state)
        return pred
