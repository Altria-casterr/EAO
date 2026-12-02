"""Root-Cause Attribution Engine + Baseline Comparators (Vanilla ASPIRE vs Jump-Only vs Ours-Full).

Implements three distinct attribution strategies on the exact same ``LoadedRun`` input:
  1. ``VanillaAspireBaseline``:
     Mirrors original ASPIRE Step 1 log inspection without Stage abstraction or Readiness contracts.
     Scans flat API errors, exceptions, and end-of-episode outcome flags.
  2. ``JumpOnlyAblation`` (Ours w/o Readiness Backtracking & w/o Escape Refinement):
     Uses API-grounded Stages and Completion contracts, attributing the fault directly to the first
     Stage whose Completion deviation jumps (symptom == root cause).
  3. ``ContractCausalAttributor`` (Ours-Full):
     Combines Completion + Readiness dual contracts, CEGAR Contract Escape Refinement, and backward
     causal tracing across Physical Readiness edges and AST Dataflow edges, producing a falsifiable
     Expected Observable Change hypothesis.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from .contracts import ContractEvaluator, StageContractEval
from .loader import LoadedRun
from .stage_binder import PlannedStage, StageBinder


@dataclass
class AttributionReport:
    method: str
    has_fault: bool
    symptom_phase: str
    root_cause_phase: str
    root_cause_stage_id: str
    root_cause_lines: tuple[int, int]
    detected_fault_phases: list[str]
    contract_escape_triggered: bool
    decisive_evidence: str
    verifiable_fix_hypothesis: str
    stage_table: list[dict[str, Any]] = field(default_factory=list)


def _build_verifiable_hypothesis(
    root_stage: PlannedStage,
    symptom_stage: PlannedStage,
    st_eval: StageContractEval,
) -> str:
    violated = [p for p in st_eval.predicates if p.status in ("VIOLATED", "MARGINAL")]
    ev = violated[0].evidence_summary if violated else "deviation detected"
    start_ln, end_ln = root_stage.primary_line_span
    if root_stage.phase == "perceive":
        return (
            f"Patch {root_stage.stage_id} (lines {start_ln}-{end_ln}): refine point-cloud trimming / relative candidate gate. "
            f"Expected observable shift: {root_stage.stage_id}.Readiness -> SAT (>=1 valid target geometry) "
            f"and downstream {symptom_stage.stage_id} executes with target visual identity preserved. [Trigger: {ev}]"
        )
    if root_stage.phase == "approach":
        return (
            f"Patch {root_stage.stage_id} (lines {start_ln}-{end_ln}): split approach waypoints or re-issue move_to_pose until measured eef error <= tolerance before closing gripper. "
            f"Expected observable shift: {root_stage.stage_id} final_position_error_m <= 6mm (Readiness -> SAT) "
            f"and {symptom_stage.stage_id} grip jaw width stays > hold_floor without slip. [Trigger: {ev}]"
        )
    if root_stage.phase == "acquire":
        return (
            f"Patch {root_stage.stage_id} (lines {start_ln}-{end_ln}): add empty-jaw calibration check after close_gripper and retry approach on empty pinch. "
            f"Expected observable shift: {root_stage.stage_id} post-close jaw_end > hold_floor + 0.05. [Trigger: {ev}]"
        )
    return (
        f"Patch {root_stage.stage_id} (lines {start_ln}-{end_ln}): increase verified pull/transport stroke budget or re-grip continuation until net held displacement >= 85% of target stroke. "
        f"Expected observable shift: {root_stage.stage_id}.Completion -> SAT with full goal displacement. [Trigger: {ev}]"
    )


class VanillaAspireBaseline:
    """Flat trace/error log heuristic matching naive single-pass trace debugging without Stage contracts."""

    def diagnose(self, run: LoadedRun, stages: list[PlannedStage]) -> AttributionReport:
        # 1. Runtime / syntax crash
        if not run.outcome.get("program_ok", True):
            err = (run.outcome.get("error") or {}).get("message", "program_error")
            return AttributionReport(
                method="GroupA_Vanilla_FlatTrace",
                has_fault=True,
                symptom_phase="program_init",
                root_cause_phase="program_init",
                root_cause_stage_id="program_init",
                root_cause_lines=(1, 5),
                detected_fault_phases=["program_init"],
                contract_escape_triggered=False,
                decisive_evidence=err,
                verifiable_fix_hypothesis="Fix runtime exception so program_ok becomes True.",
            )

        # 2. Naive flat scan of failed API calls in trace/events.jsonl!
        # Classic failure mode of flat trace scanners:
        #   - On soup v02 (ep08), release/retract at the end has ok=False (due to mid-release success termination) -> FALSE POSITIVE if blinded to task_success!
        #   - On soup v01 (ep07), sees grasp move ok=False in approach, completely misses S1 wrong-object selection!
        #   - On drawer v01 seed 51/53, sees ok=False or zero displacement, or gets fooled by drawer v02 self-reported opened=True!
        failed_calls = [c for c in run.top_calls if not c.ok]
        if failed_calls:
            # Map last/most prominent failed call back to whichever stage contains it
            last_fail = failed_calls[-1]
            owner = next(
                (s for s in stages if last_fail.call_order in s.matched_call_indices),
                stages[-1] if stages else None,
            )
            phase = owner.phase if owner else "manipulate"
            lines = owner.primary_line_span if owner else (1, 1)
            return AttributionReport(
                method="GroupA_Vanilla_FlatTrace",
                has_fault=True,
                symptom_phase=phase,
                root_cause_phase=phase,
                root_cause_stage_id=owner.stage_id if owner else "unknown",
                root_cause_lines=lines,
                detected_fault_phases=[phase],
                contract_escape_triggered=False,
                decisive_evidence=f"API call {last_fail.name} (#{last_fail.call_order}) returned ok=False: {last_fail.error_message}",
                verifiable_fix_hypothesis=f"Adjust parameters of {last_fail.name} so it returns ok=True.",
            )

        # 3. Check zero motion calls
        motion_calls = [c for c in run.top_calls if c.step_slice is not None]
        if not motion_calls:
            st0 = stages[0] if stages else None
            return AttributionReport(
                method="GroupA_Vanilla_FlatTrace",
                has_fault=True,
                symptom_phase="perceive",
                root_cause_phase="perceive",
                root_cause_stage_id=st0.stage_id if st0 else "S1_perceive",
                root_cause_lines=st0.primary_line_span if st0 else (1, 20),
                detected_fault_phases=["perceive"],
                contract_escape_triggered=False,
                decisive_evidence="0 motion steps executed in episode",
                verifiable_fix_hypothesis="Relax candidate filtering so motion calls execute.",
            )

        # 4. Trust program's self-reported result if all API calls returned ok=True!
        if isinstance(run.program_result, dict):
            dr = run.program_result.get("drawer") or {}
            if isinstance(dr, dict) and dr.get("opened") is True:
                return AttributionReport(
                    method="GroupA_Vanilla_FlatTrace",
                    has_fault=False,
                    symptom_phase="none",
                    root_cause_phase="none",
                    root_cause_stage_id="none",
                    root_cause_lines=(0, 0),
                    detected_fault_phases=[],
                    contract_escape_triggered=False,
                    decisive_evidence="all API calls ok=True and program self-reported opened=True",
                    verifiable_fix_hypothesis="none",
                )

        return AttributionReport(
            method="GroupA_Vanilla_FlatTrace",
            has_fault=False,
            symptom_phase="none",
            root_cause_phase="none",
            root_cause_stage_id="none",
            root_cause_lines=(0, 0),
            detected_fault_phases=[],
            contract_escape_triggered=False,
            decisive_evidence="no API errors in flat trace",
            verifiable_fix_hypothesis="none",
        )


class ContractCausalAttributor:
    """Implements both Group B (Jump-Only Ablation) and Group C (Ours-Full Dual-Contract + Causal DAG)."""

    def __init__(self, vlm_endpoint: str | None = None) -> None:
        self.binder = StageBinder()
        self.evaluator = ContractEvaluator(vlm_endpoint=vlm_endpoint)

    def diagnose(
        self,
        run: LoadedRun,
        *,
        enable_readiness_and_dag: bool = True,
        enable_escape_refinement: bool = True,
        dev_task_success: bool | None = None,
    ) -> AttributionReport:
        method_name = (
            "GroupC_Ours_Full"
            if (enable_readiness_and_dag and enable_escape_refinement)
            else "GroupB_Ours_JumpOnly"
        )

        # Handle Stage 0 runtime / AST crash before any API call runs
        if not run.outcome.get("program_ok", True) and len(run.top_calls) == 0:
            err = (run.outcome.get("error") or {}).get("message", "program_error")
            return AttributionReport(
                method=method_name,
                has_fault=True,
                symptom_phase="program_init",
                root_cause_phase="program_init",
                root_cause_stage_id="S0_program_init",
                root_cause_lines=(1, 5),
                detected_fault_phases=["program_init"],
                contract_escape_triggered=False,
                decisive_evidence=f"Program aborted before first public API call: {err}",
                verifiable_fix_hypothesis=(
                    "Remove restricted import / invalid AST construct in lines 1-5. "
                    "Expected observable shift: program_ok -> True and S1_perceive executes >=1 API call."
                ),
            )

        stages, parse_err = self.binder.analyze_program(run.program_source)
        if parse_err or not stages:
            return AttributionReport(
                method=method_name,
                has_fault=True,
                symptom_phase="program_init",
                root_cause_phase="program_init",
                root_cause_stage_id="S0_syntax",
                root_cause_lines=(1, 5),
                detected_fault_phases=["program_init"],
                contract_escape_triggered=False,
                decisive_evidence=parse_err or "empty stage list",
                verifiable_fix_hypothesis="Fix syntax error.",
            )

        self.binder.align_calls_to_stages(stages, run.top_calls)
        evals = self.evaluator.evaluate_all_stages(run, stages)

        # Check Contract Escape (all executed stages have Completion == SAT, no NOT_REACHED, yet dev_task_success is False)
        escape_triggered = False
        any_not_reached = any(s.execution_state == "NOT_REACHED" for s in stages)
        any_comp_violated = any(evals[s.stage_id].completion_status == "VIOLATED" for s in stages)

        if (
            enable_escape_refinement
            and not any_not_reached
            and not any_comp_violated
            and dev_task_success is False
        ):
            new_pred = self.evaluator.synthesize_escape_predicate(run, stages, evals)
            if new_pred is not None:
                escape_triggered = True
                any_comp_violated = True

        stage_summary_rows = [
            {
                "stage_id": s.stage_id,
                "phase": s.phase,
                "lines": s.primary_line_span,
                "exec": s.execution_state,
                "calls": len(s.matched_call_indices),
                "completion": evals[s.stage_id].completion_status,
                "readiness": evals[s.stage_id].readiness_status,
                "deviation": evals[s.stage_id].deviation_score,
                "dataflow_in": s.dataflow_in,
            }
            for s in stages
        ]

        # Collect all phases with explicit Completion or Readiness violations (for compound fault reporting)
        compound_phases: list[str] = []
        for s in stages:
            ev = evals[s.stage_id]
            if ev.completion_status == "VIOLATED" or (
                enable_readiness_and_dag and ev.readiness_status == "VIOLATED"
            ):
                if s.phase not in compound_phases:
                    compound_phases.append(s.phase)

        # Step 1: Identify first explicit symptom stage s_star
        s_star: PlannedStage | None = None
        for s in stages:
            if s.execution_state == "NOT_REACHED" or evals[s.stage_id].completion_status == "VIOLATED":
                s_star = s
                break

        if s_star is None:
            return AttributionReport(
                method=method_name,
                has_fault=False,
                symptom_phase="none",
                root_cause_phase="none",
                root_cause_stage_id="none",
                root_cause_lines=(0, 0),
                detected_fault_phases=[],
                contract_escape_triggered=escape_triggered,
                decisive_evidence="All Stage Completion contracts satisfied (post-termination artifacts ignored).",
                verifiable_fix_hypothesis="none",
                stage_table=stage_summary_rows,
            )

        # Case A: Early gate abort (s_star was NOT_REACHED -> gate just before s_star aborted)
        if s_star.execution_state == "NOT_REACHED":
            gate_stage = stages[max(0, s_star.index - 1)]
            if not enable_readiness_and_dag:
                # Jump-only without readiness blames the first unreached stage itself!
                return AttributionReport(
                    method=method_name,
                    has_fault=True,
                    symptom_phase=s_star.phase,
                    root_cause_phase=s_star.phase,
                    root_cause_stage_id=s_star.stage_id,
                    root_cause_lines=s_star.primary_line_span,
                    detected_fault_phases=[s_star.phase],
                    contract_escape_triggered=escape_triggered,
                    decisive_evidence=f"{s_star.stage_id} has deviation=1.0 (NOT_REACHED)",
                    verifiable_fix_hypothesis=f"Inspect {s_star.stage_id}.",
                    stage_table=stage_summary_rows,
                )
            gate_eval = evals[gate_stage.stage_id]
            return AttributionReport(
                method=method_name,
                has_fault=True,
                symptom_phase=s_star.phase,
                root_cause_phase=gate_stage.phase,
                root_cause_stage_id=gate_stage.stage_id,
                root_cause_lines=gate_stage.primary_line_span,
                detected_fault_phases=compound_phases or [gate_stage.phase],
                contract_escape_triggered=escape_triggered,
                decisive_evidence="; ".join(p.evidence_summary for p in gate_eval.predicates),
                verifiable_fix_hypothesis=_build_verifiable_hypothesis(gate_stage, s_star, gate_eval),
                stage_table=stage_summary_rows,
            )

        # Group B (Jump-Only Ablation): stop immediately at s_star!
        if not enable_readiness_and_dag:
            s_eval = evals[s_star.stage_id]
            return AttributionReport(
                method=method_name,
                has_fault=True,
                symptom_phase=s_star.phase,
                root_cause_phase=s_star.phase,
                root_cause_stage_id=s_star.stage_id,
                root_cause_lines=s_star.primary_line_span,
                detected_fault_phases=[s_star.phase],
                contract_escape_triggered=escape_triggered,
                decisive_evidence="; ".join(
                    p.evidence_summary for p in s_eval.predicates if p.status == "VIOLATED"
                ),
                verifiable_fix_hypothesis=_build_verifiable_hypothesis(s_star, s_star, s_eval),
                stage_table=stage_summary_rows,
            )

        # Group C (Ours-Full): Backward Causal Tracing along Physical Readiness + AST Dataflow DAG!
        suspect_ancestors: list[tuple[PlannedStage, str]] = []

        # 1) Walk backward along physical Readiness chain (handles multi-step margin degradation: S2 -> S3 -> S4!)
        cursor = s_star.index - 1
        while cursor >= 0:
            prev_st = stages[cursor]
            prev_ev = evals[prev_st.stage_id]
            if prev_ev.readiness_status in ("VIOLATED", "MARGINAL") or prev_ev.completion_status == "VIOLATED":
                suspect_ancestors.append(
                    (prev_st, f"physical_readiness_chain({prev_st.stage_id}.Readiness={prev_ev.readiness_status})")
                )
                cursor -= 1
            else:
                break

        # 2) Check AST Dataflow ancestors feeding variables into s_star (or into suspect ancestors)
        check_targets = [s_star] + [sa for sa, _ in suspect_ancestors]
        for tgt in check_targets:
            for anc_id, shared_vars in tgt.dataflow_in.items():
                anc_st = next((x for x in stages if x.stage_id == anc_id), None)
                if anc_st is not None and evals[anc_id].has_violation_or_low_margin():
                    suspect_ancestors.append(
                        (anc_st, f"ast_dataflow({anc_id} --{shared_vars}--> {tgt.stage_id})")
                    )

        if suspect_ancestors:
            # Earliest contaminated ancestor is the decisive root cause!
            suspect_ancestors.sort(key=lambda pair: pair[0].index)
            root_st, trace_reason = suspect_ancestors[0]
        else:
            root_st, trace_reason = s_star, "local_stage_execution"

        root_ev = evals[root_st.stage_id]
        sym_ev = evals[s_star.stage_id]
        ev_pieces = [
            f"[Causal Trace: {trace_reason}]",
            *(p.evidence_summary for p in root_ev.predicates if p.status in ("VIOLATED", "MARGINAL")),
        ]
        if root_st.stage_id != s_star.stage_id:
            ev_pieces.extend(
                f"(Downstream symptom @ {s_star.stage_id}: {p.evidence_summary})"
                for p in sym_ev.predicates
                if p.status == "VIOLATED"
            )

        if root_st.phase not in compound_phases:
            compound_phases.insert(0, root_st.phase)

        return AttributionReport(
            method=method_name,
            has_fault=True,
            symptom_phase=s_star.phase,
            root_cause_phase=root_st.phase,
            root_cause_stage_id=root_st.stage_id,
            root_cause_lines=root_st.primary_line_span,
            detected_fault_phases=compound_phases,
            contract_escape_triggered=escape_triggered,
            decisive_evidence=" | ".join(ev_pieces),
            verifiable_fix_hypothesis=_build_verifiable_hypothesis(root_st, s_star, root_ev),
            stage_table=stage_summary_rows,
        )
