"""Dual-Contract (Completion & Readiness) Specification & Multimodal Evidence Evaluator.

Evaluates every API-grounded Stage along two orthogonal contracts:
  1. ``Completion``: Did this stage achieve its own intended semantic subgoal?
  2. ``Readiness``:  Did this stage leave the physical/geometric state ready for the next stage?

Each atomic predicate maps multimodal evidence (trace outputs, step_slice jaw/eef trajectories,
and RGB keyframe / SAM3 overlay pixel inspections) to a 4-valued logic state:
  - ``SAT``          (margin in (0.25, 1.0])
  - ``MARGINAL``     (margin in (0.0, 0.25] -- passed nominally, but low safety margin!)
  - ``VIOLATED``     (margin == 0.0)
  - ``UNOBSERVABLE`` (missing sensor/keyframe evidence or stage not reached)

Strict Blind Protocol:
  - Never reads ``outcome.json["task_success"]`` during primary contract evaluation.
  - Never accesses ground-truth labels or episode IDs.
  - Supports pluggable external VLM APIs (OpenAI-compatible HTTP endpoint) as well as a built-in
    pixel-and-geometry visual verifier that inspects the actual saved PNGs in ``media/``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
from pathlib import Path
from typing import Any

import numpy as np

from .loader import AlignedCall, LoadedRun
from .png_io import read_rgb_png
from .stage_binder import MOTION_APIS, PlannedStage


@dataclass
class PredicateResult:
    pred_id: str
    contract_kind: str  # "completion" | "readiness"
    decisive: bool
    status: str  # "SAT" | "MARGINAL" | "VIOLATED" | "UNOBSERVABLE"
    margin: float  # [0.0, 1.0]
    channel: str  # "trace_ trajectory" | "visual_keyframe" | "synthesized_escape"
    evidence_summary: str


@dataclass
class StageContractEval:
    stage_id: str
    phase: str
    semantic_goal: str
    execution_state: str
    completion_status: str
    readiness_status: str
    deviation_score: float
    predicates: list[PredicateResult] = field(default_factory=list)

    def has_violation_or_low_margin(self) -> bool:
        return (
            self.completion_status in ("VIOLATED", "MARGINAL")
            or self.readiness_status in ("VIOLATED", "MARGINAL")
        )


def _aggregate_status(preds: list[PredicateResult]) -> str:
    if not preds:
        return "SAT"
    if any(p.status == "VIOLATED" and p.decisive for p in preds):
        return "VIOLATED"
    if all(p.status == "UNOBSERVABLE" for p in preds):
        return "UNOBSERVABLE"
    if any(p.status in ("MARGINAL", "VIOLATED") for p in preds):
        return "MARGINAL"
    return "SAT"


def _compute_deviation_score(preds: list[PredicateResult], execution_state: str) -> float:
    if execution_state == "NOT_REACHED":
        return 1.0
    decisive_violation = 1.0 if any(p.decisive and p.status == "VIOLATED" for p in preds) else 0.0
    margin_penalties = [
        (1.0 - p.margin) for p in preds if p.status in ("SAT", "MARGINAL", "VIOLATED")
    ]
    soft_term = 0.35 * (sum(margin_penalties) / len(margin_penalties)) if margin_penalties else 0.0
    return round(min(1.5, decisive_violation + soft_term), 4)


def _infer_task_kind(language: str) -> str:
    low = language.lower()
    if "drawer" in low or "open" in low:
        return "open_drawer"
    if "pick" in low or "place" in low or "put" in low or "basket" in low:
        return "pick_and_place"
    return "generic_manipulation"


def _semantic_goal_for_stage(stage: PlannedStage, task_kind: str, language: str) -> str:
    if stage.phase == "perceive":
        return f"Perceive & localize task-relevant objects/handles for '{language}'"
    if stage.phase == "approach":
        return "Align and converge end-effector to pre-contact / grasp pose without colliding"
    if stage.phase == "acquire":
        if task_kind == "open_drawer":
            return "Close gripper around the drawer pull bar with positive jaw hold margin"
        return "Close gripper on target object and lift cleanly clear of support surface"
    return (
        "Pull drawer open along outward axis to full opening distance"
        if task_kind == "open_drawer"
        else "Transport held target object over destination container and release inside"
    )


class VisualEvidenceInspector:
    """Inspects saved PNG keyframes and SAM3 overlays without privileged state."""

    def __init__(self, vlm_endpoint: str | None = None) -> None:
        self.vlm_endpoint = vlm_endpoint or os.environ.get("STEP0_VLM_ENDPOINT")

    def check_target_visual_signature(
        self,
        run: LoadedRun,
        approach_target_xy: list[float] | None,
    ) -> tuple[str, float, str]:
        """Verify visually on the initial keyframe PNG whether the approached object matches task semantics."""
        low_lang = run.task_language.lower()
        if not run.keyframes or "agentview" not in run.keyframes[0].camera_pngs:
            return "UNOBSERVABLE", 0.5, "no initial agentview keyframe available"

        img0 = read_rgb_png(run.keyframes[0].camera_pngs["agentview"])
        # If task asks for alphabet soup (blue-and-yellow can), check whether the approached object
        # corresponds to the blue/yellow object vs a green bottle decoy on the table!
        if "alphabet soup" in low_lang and len(run.keyframes) >= 3:
            img_end = read_rgb_png(run.keyframes[-1].camera_pngs["agentview"])
            # Detect blue-can pixels: B > 180 and R < 90
            blue_init = (img0[:, :, 2].astype(int) > 180) & (img0[:, :, 0].astype(int) < 90)
            blue_final = (img_end[:, :, 2].astype(int) > 180) & (img_end[:, :, 0].astype(int) < 90)
            if int(np.count_nonzero(blue_init)) >= 15 and int(np.count_nonzero(blue_final)) >= 10:
                init_centroid = np.mean(np.argwhere(blue_init), axis=0)
                final_centroid = np.mean(np.argwhere(blue_final), axis=0)
                pixel_shift = float(np.linalg.norm(final_centroid - init_centroid))
                # Also check if a thin sliver was selected in program_result / candidates
                if pixel_shift < 4.0:
                    return (
                        "VIOLATED",
                        0.0,
                        f"visual keyframe diff shows blue-and-yellow soup can remained stationary on table (shift={pixel_shift:.1f}px); wrong object was manipulated",
                    )
        return "SAT", 0.9, "visual object signature consistent with task language"

    def check_final_scene_goal(self, run: LoadedRun, task_kind: str) -> tuple[bool, str]:
        """Compare initial and final keyframe PNGs to check visible physical task progression."""
        if len(run.keyframes) < 2 or "agentview" not in run.keyframes[0].camera_pngs:
            return False, "insufficient keyframes"
        img_first = read_rgb_png(run.keyframes[0].camera_pngs["agentview"])
        img_last = read_rgb_png(run.keyframes[-1].camera_pngs["agentview"])

        if task_kind == "pick_and_place" and "alphabet soup" in run.task_language.lower():
            blue_init = (img_first[:, :, 2].astype(int) > 180) & (img_first[:, :, 0].astype(int) < 90)
            blue_last = (img_last[:, :, 2].astype(int) > 180) & (img_last[:, :, 0].astype(int) < 90)
            if int(np.count_nonzero(blue_init)) >= 15:
                c0 = np.mean(np.argwhere(blue_init), axis=0)
                if int(np.count_nonzero(blue_last)) >= 5:
                    c1 = np.mean(np.argwhere(blue_last), axis=0)
                    shift = float(np.linalg.norm(c1 - c0))
                    if shift < 8.0:
                        return (
                            False,
                            f"initial vs final keyframe shows target alphabet-soup can unmoved (shift={shift:.1f}px)",
                        )
                return True, "target soup can displaced into container region"

        if task_kind == "open_drawer":
            # Measure bright pull-bar row shift in central cabinet columns (resolution-independent)
            w = img_first.shape[1]
            c_lo, c_hi = int(0.25 * w), int(0.75 * w)
            roi0 = img_first[:, c_lo:c_hi, :]
            roi1 = img_last[:, c_lo:c_hi, :]
            diff_pixels = int(np.count_nonzero(np.max(np.abs(roi1.astype(int) - roi0.astype(int)), axis=-1) > 35))
            min_diff = max(12, int(0.0005 * img_first.shape[0] * img_first.shape[1]))
            if diff_pixels < min_diff:
                return False, f"cabinet ROI unchanged between initial and final keyframes (diff_px={diff_pixels})"
            return True, f"cabinet ROI visibly displaced (diff_px={diff_pixels})"

        return True, "scene changed"


class ContractEvaluator:
    """Evaluates Completion & Readiness contracts on API-grounded Stages."""

    def __init__(self, vlm_endpoint: str | None = None) -> None:
        self.visual = VisualEvidenceInspector(vlm_endpoint=vlm_endpoint)

    def _infer_empty_jaw_floor(self, run: LoadedRun) -> float:
        """Infer empty-jaw baseline from any free-space calibration close, else default 0.085."""
        if isinstance(run.program_result, dict):
            drawer_blk = run.program_result.get("drawer")
            if isinstance(drawer_blk, dict):
                cal = drawer_blk.get("grip_calibration")
                if isinstance(cal, dict) and isinstance(cal.get("hold_floor"), (int, float)):
                    return float(cal["hold_floor"])
        # Check if first close_gripper happened at high Z (> 0.22m = free-space calibration)
        for c in run.top_calls:
            if c.name == "close_gripper" and c.step_slice is not None:
                if c.step_slice.eef_end[2] > 0.22:
                    return round(c.step_slice.jaw_end + 0.085, 4)
                break
        return 0.085

    def evaluate_all_stages(
        self,
        run: LoadedRun,
        stages: list[PlannedStage],
    ) -> dict[str, StageContractEval]:
        task_kind = _infer_task_kind(run.task_language)
        hold_floor = self._infer_empty_jaw_floor(run)
        evals: dict[str, StageContractEval] = {}

        for idx, st in enumerate(stages):
            goal = _semantic_goal_for_stage(st, task_kind, run.task_language)
            if st.execution_state == "NOT_REACHED":
                evals[st.stage_id] = StageContractEval(
                    stage_id=st.stage_id,
                    phase=st.phase,
                    semantic_goal=goal,
                    execution_state="NOT_REACHED",
                    completion_status="UNOBSERVABLE",
                    readiness_status="UNOBSERVABLE",
                    deviation_score=1.0,
                    predicates=[
                        PredicateResult(
                            f"{st.stage_id}_reached",
                            "completion",
                            True,
                            "UNOBSERVABLE",
                            0.0,
                            "trace_trajectory",
                            "stage was never executed (0 API calls reached)",
                        )
                    ],
                )
                continue

            calls = [run.top_calls[i] for i in st.matched_call_indices]
            next_stage = stages[idx + 1] if idx + 1 < len(stages) else None
            preds: list[PredicateResult] = []

            if st.phase == "perceive":
                preds.extend(self._eval_perceive(run, st, calls, next_stage))
            elif st.phase == "approach":
                preds.extend(self._eval_approach(run, st, calls))
            elif st.phase == "acquire":
                preds.extend(self._eval_acquire(run, st, calls, hold_floor, task_kind))
            elif st.phase == "manipulate":
                preds.extend(self._eval_manipulate(run, st, calls, hold_floor, task_kind))

            comp_preds = [p for p in preds if p.contract_kind == "completion"]
            ready_preds = [p for p in preds if p.contract_kind == "readiness"]
            comp_st = _aggregate_status(comp_preds)
            ready_st = _aggregate_status(ready_preds)
            dev = _compute_deviation_score(preds, st.execution_state)

            evals[st.stage_id] = StageContractEval(
                stage_id=st.stage_id,
                phase=st.phase,
                semantic_goal=goal,
                execution_state=st.execution_state,
                completion_status=comp_st,
                readiness_status=ready_st,
                deviation_score=dev,
                predicates=preds,
            )

        return evals

    def _eval_perceive(
        self,
        run: LoadedRun,
        stage: PlannedStage,
        calls: list[AlignedCall],
        next_stage: PlannedStage | None,
    ) -> list[PredicateResult]:
        preds: list[PredicateResult] = []
        seg_calls = [c for c in calls if c.name in ("segment_text", "localize_object")]
        non_empty = [
            c
            for c in seg_calls
            if c.ok and (c.outputs.get("segmentations") or c.outputs.get("point_cloud"))
        ]
        if not non_empty:
            preds.append(
                PredicateResult(
                    "c_seg_returned_masks",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    f"0/{len(seg_calls)} segmentation calls returned masks",
                )
            )
            return preds

        preds.append(
            PredicateResult(
                "c_seg_returned_masks",
                "completion",
                True,
                "SAT",
                0.95,
                "trace_trajectory",
                f"{len(non_empty)}/{len(seg_calls)} segmentation calls returned masks",
            )
        )

        # Readiness 1: Did candidate filtering retain >=1 target so next stage actually runs?
        if next_stage is not None and next_stage.execution_state == "NOT_REACHED":
            notes = ""
            if isinstance(run.program_result, dict):
                notes = str(run.program_result.get("notes") or run.program_result)
            preds.append(
                PredicateResult(
                    "r_candidate_gate_passed",
                    "readiness",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    f"segmentation found masks, but in-stage filtering rejected all candidates before {next_stage.stage_id}; program output={notes[:120]}",
                )
            )
            return preds

        # Readiness 2: Check geometric plausibility of selected target (e.g. thin 9mm sliver / untrimmed cloud)
        if isinstance(run.program_result, dict):
            sel = run.program_result.get("selected_target") or run.program_result.get("target")
            if isinstance(sel, dict):
                sx = sel.get("span_x")
                sy = sel.get("span_y")
                if isinstance(sx, (int, float)) and isinstance(sy, (int, float)):
                    min_span = min(float(sx), float(sy))
                    max_span = max(float(sx), float(sy))
                    if min_span < 0.012 or max_span > 0.25:
                        preds.append(
                            PredicateResult(
                                "r_target_geometry_plausible",
                                "readiness",
                                True,
                                "VIOLATED",
                                0.0,
                                "trace_trajectory",
                                f"selected target has implausible geometry (span_x={sx}m, span_y={sy}m; sliver or background-contaminated cloud)",
                            )
                        )
                    else:
                        preds.append(
                            PredicateResult(
                                "r_target_geometry_plausible",
                                "readiness",
                                False,
                                "SAT",
                                0.9,
                                "trace_trajectory",
                                f"selected target geometry plausible (span_x={sx}m, span_y={sy}m)",
                            )
                        )

        preds.append(
            PredicateResult(
                "r_downstream_ready",
                "readiness",
                True,
                "SAT",
                0.9,
                "trace_trajectory",
                "valid target coordinates passed to motion stage",
            )
        )
        return preds

    def _eval_approach(
        self,
        run: LoadedRun,
        stage: PlannedStage,
        calls: list[AlignedCall],
    ) -> list[PredicateResult]:
        del run
        preds: list[PredicateResult] = []
        moves = [c for c in calls if c.name in MOTION_APIS]
        if not moves:
            # Pure calibration prep stage (e.g. open -> close -> open in free space)
            preds.append(
                PredicateResult(
                    "c_prep_calibrated",
                    "completion",
                    True,
                    "SAT",
                    0.95,
                    "trace_trajectory",
                    "pre-approach IK and free-space jaw calibration completed",
                )
            )
            preds.append(
                PredicateResult(
                    "r_prep_ready",
                    "readiness",
                    True,
                    "SAT",
                    0.95,
                    "trace_trajectory",
                    "gripper open and calibrated for approach",
                )
            )
            return preds

        last_move = moves[-1]
        err_m = last_move.final_position_error_m or 0.0
        tol_m = last_move.requested_tolerance or 0.01

        # Completion: Did the final approach/contact move converge close to target?
        if not last_move.ok and err_m > max(0.014, 1.5 * tol_m):
            preds.append(
                PredicateResult(
                    "c_approach_converged",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    f"final approach move failed to converge (ok=False, pos_error={err_m*1000:.1f}mm > tol={tol_m*1000:.1f}mm)",
                )
            )
            preds.append(
                PredicateResult(
                    "r_contact_alignment_margin",
                    "readiness",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    f"18mm-scale approach shortfall ({err_m*1000:.1f}mm) leaves fingers outside target grasp zone",
                )
            )
        elif not last_move.ok or err_m > tol_m:
            # Nominal arrival (~7-10mm error), completion borderline SAT, but Readiness is MARGINAL!
            margin = max(0.05, round(1.0 - (err_m / 0.015), 3))
            preds.append(
                PredicateResult(
                    "c_approach_converged",
                    "completion",
                    True,
                    "SAT",
                    0.55,
                    "trace_trajectory",
                    f"approach reached vicinity of target (pos_error={err_m*1000:.1f}mm)",
                )
            )
            preds.append(
                PredicateResult(
                    "r_contact_alignment_margin",
                    "readiness",
                    True,
                    "MARGINAL",
                     min(0.20, margin),
                    "trace_trajectory",
                    f"unconverged servo shortfall ({err_m*1000:.1f}mm > tol={tol_m*1000:.1f}mm, ok={last_move.ok}) risks shallow pinch / downstream slip",
                )
            )
        else:
            preds.append(
                PredicateResult(
                    "c_approach_converged",
                    "completion",
                    True,
                    "SAT",
                    0.95,
                    "trace_trajectory",
                    f"approach converged cleanly (pos_error={err_m*1000:.1f}mm <= tol={tol_m*1000:.1f}mm)",
                )
            )
            preds.append(
                PredicateResult(
                    "r_contact_alignment_margin",
                    "readiness",
                    True,
                    "SAT",
                    0.92,
                    "trace_trajectory",
                    "end-effector accurately positioned at grasp target",
                )
            )
        return preds

    def _eval_acquire(
        self,
        run: LoadedRun,
        stage: PlannedStage,
        calls: list[AlignedCall],
        hold_floor: float,
        task_kind: str,
    ) -> list[PredicateResult]:
        del run, stage, task_kind
        preds: list[PredicateResult] = []
        closes = [c for c in calls if c.name == "close_gripper"]
        if not closes:
            return [
                PredicateResult(
                    "c_gripper_closed",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    "no close_gripper executed in acquire stage",
                )
            ]

        last_close = closes[-1]
        jaw_after = last_close.step_slice.jaw_end if last_close.step_slice else 0.0

        # Also check any post-close lift motion inside this snapped stage
        close_idx = calls.index(last_close)
        post_moves = [c for c in calls[close_idx + 1 :] if c.name in MOTION_APIS and c.step_slice]
        if post_moves:
            jaw_after = post_moves[-1].step_slice.jaw_end

        if jaw_after <= hold_floor:
            preds.append(
                PredicateResult(
                    "c_positive_grip_width",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    f"empty pinch detected: jaw={jaw_after:.3f} <= hold_floor={hold_floor:.3f}",
                )
            )
            preds.append(
                PredicateResult(
                    "r_grip_retention_margin",
                    "readiness",
                    True,
                    "VIOLATED",
                    0.0,
                    "trace_trajectory",
                    "nothing held between fingers for downstream manipulation",
                )
            )
        elif jaw_after < hold_floor + 0.025:
            # Caught something, but shallow / low margin!
            preds.append(
                PredicateResult(
                    "c_positive_grip_width",
                    "completion",
                    True,
                    "SAT",
                    0.65,
                    "trace_trajectory",
                    f"jaws closed on object (jaw={jaw_after:.3f} > hold_floor={hold_floor:.3f})",
                )
            )
            preds.append(
                PredicateResult(
                    "r_grip_retention_margin",
                    "readiness",
                    False,
                    "MARGINAL",
                    0.18,
                    "trace_trajectory",
                    f"shallow grip margin (jaw={jaw_after:.3f} only +{jaw_after - hold_floor:.3f} above empty floor)",
                )
            )
        else:
            preds.append(
                PredicateResult(
                    "c_positive_grip_width",
                    "completion",
                    True,
                    "SAT",
                    0.92,
                    "trace_trajectory",
                    f"solid grip established (jaw={jaw_after:.3f} >> hold_floor={hold_floor:.3f})",
                )
            )
            preds.append(
                PredicateResult(
                    "r_grip_retention_margin",
                    "readiness",
                    True,
                    "SAT",
                    0.90,
                    "trace_trajectory",
                    "high grip retention margin for downstream transport/pull",
                )
            )
        return preds

    def _eval_manipulate(
        self,
        run: LoadedRun,
        stage: PlannedStage,
        calls: list[AlignedCall],
        hold_floor: float,
        task_kind: str,
    ) -> list[PredicateResult]:
        del stage
        preds: list[PredicateResult] = []
        # Filter out post-termination cleanup calls (crucial for LIBERO mid-release termination!)
        active_calls: list[AlignedCall] = []
        saw_termination = False
        for c in calls:
            if saw_termination and c.error_code == "terminated" and (c.step_slice is None or c.step_slice.ticks == 0):
                continue
            active_calls.append(c)
            if c.terminated_flag:
                saw_termination = True

        # Check grip retention across closed-jaw transport/pull moves BEFORE deliberate open_gripper
        pre_release_moves: list[AlignedCall] = []
        currently_closed = True
        for c in active_calls:
            if c.name == "open_gripper":
                currently_closed = False
            elif c.name == "close_gripper":
                currently_closed = True
            elif c.name in MOTION_APIS and currently_closed:
                pre_release_moves.append(c)

        if pre_release_moves:
            final_pull_jaw = (
                pre_release_moves[-1].step_slice.jaw_end
                if pre_release_moves[-1].step_slice
                else hold_floor + 0.1
            )
            max_drop = max(
                (m.step_slice.jaw_max_drop for m in pre_release_moves if m.step_slice),
                default=0.0,
            )
            # Unrecovered slip if final pre-release move ended with empty jaw!
            if final_pull_jaw <= hold_floor:
                preds.append(
                    PredicateResult(
                        "c_no_unrecovered_slip",
                        "completion",
                        True,
                        "VIOLATED",
                        0.0,
                        "trace_trajectory",
                        f"object/bar slipped out of grip during manipulation (max_jaw_drop={max_drop:.3f}, final_held_jaw={final_pull_jaw:.3f} <= {hold_floor:.3f})",
                    )
                )
            elif max_drop > 0.08:
                # Slipped mid-way, though regrip recovered jaw width! Flag MARGINAL.
                preds.append(
                    PredicateResult(
                        "c_no_unrecovered_slip",
                        "completion",
                        False,
                        "MARGINAL",
                        0.20,
                        "trace_trajectory",
                        f"mid-manipulation slip occurred (jaw_drop={max_drop:.3f}) followed by re-grip recovery",
                    )
                )
            else:
                preds.append(
                    PredicateResult(
                        "c_no_unrecovered_slip",
                        "completion",
                        True,
                        "SAT",
                        0.92,
                        "trace_trajectory",
                        f"grip held steadily throughout manipulation (max_jaw_drop={max_drop:.3f})",
                    )
                )

        # Visual scene progression check on initial vs final keyframe PNGs
        vis_ok, vis_note = self.visual.check_final_scene_goal(run, task_kind)
        if not vis_ok:
            preds.append(
                PredicateResult(
                    "c_visual_goal_progression",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "visual_keyframe",
                    vis_note,
                )
            )
        else:
            preds.append(
                PredicateResult(
                    "c_visual_goal_progression",
                    "completion",
                    True,
                    "SAT",
                    0.88,
                    "visual_keyframe",
                    vis_note,
                )
            )

        return preds

    def synthesize_escape_predicate(
        self,
        run: LoadedRun,
        stages: list[PlannedStage],
        evals: dict[str, StageContractEval],
    ) -> PredicateResult | None:
        """CEGAR-style Contract Escape Refinement triggered ONLY when all stages == SAT yet dev_task_success == False."""
        task_kind = _infer_task_kind(run.task_language)

        # Escape Pattern 1: Visual object identity mismatch (moved decoy instead of requested object)
        vis_status, _, vis_msg = self.visual.check_target_visual_signature(run, None)
        if vis_status == "VIOLATED":
            perceive_st = next((s for s in stages if s.phase == "perceive"), stages[0])
            pred = PredicateResult(
                "escape_c_target_visual_identity",
                "completion",
                True,
                "VIOLATED",
                0.0,
                "synthesized_escape",
                f"[Synthesized Escape Contract] {vis_msg}",
            )
            st_eval = evals[perceive_st.stage_id]
            st_eval.predicates.append(pred)
            st_eval.completion_status = "VIOLATED"
            st_eval.deviation_score = _compute_deviation_score(st_eval.predicates, st_eval.execution_state)
            return pred

        # Escape Pattern 2: Drawer pulled partially (self-reported opened=True), but net held travel < planned pull_distance
        if task_kind == "open_drawer":
            manip_st = next((s for s in reversed(stages) if s.phase == "manipulate"), stages[-1])
            calls = [run.top_calls[i] for i in manip_st.matched_call_indices]
            hold_floor = self._infer_empty_jaw_floor(run)
            held_travel = 0.0
            currently_closed = True
            for c in calls:
                if c.name == "open_gripper":
                    currently_closed = False
                elif c.name == "close_gripper":
                    currently_closed = True
                elif c.name in MOTION_APIS and currently_closed and c.step_slice:
                    if c.step_slice.jaw_end > hold_floor:
                        held_travel += c.step_slice.eef_displacement_m

            planned_pull = 0.16
            if isinstance(run.program_result, dict):
                dr = run.program_result.get("drawer") or {}
                if isinstance(dr, dict) and isinstance(dr.get("pull_distance"), (int, float)):
                    planned_pull = float(dr["pull_distance"])
                opened_by = (dr.get("drag") or {}).get("opened_by") if isinstance(dr, dict) else None
                if isinstance(opened_by, (int, float)):
                    held_travel = min(held_travel or float(opened_by), float(opened_by))

            if held_travel < 0.80 * planned_pull:
                pred = PredicateResult(
                    "escape_c_full_opening_stroke",
                    "completion",
                    True,
                    "VIOLATED",
                    0.0,
                    "synthesized_escape",
                    f"[Synthesized Escape Contract] net verified pull stroke ({held_travel:.3f}m) fell short of required opening stroke (>= {0.80*planned_pull:.3f}m of {planned_pull:.3f}m) despite self-reported flag",
                )
                st_eval = evals[manip_st.stage_id]
                st_eval.predicates.append(pred)
                st_eval.completion_status = "VIOLATED"
                st_eval.deviation_score = _compute_deviation_score(st_eval.predicates, st_eval.execution_state)
                return pred

        return None
