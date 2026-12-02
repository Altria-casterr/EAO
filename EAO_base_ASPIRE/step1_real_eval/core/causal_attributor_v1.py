"""Step 1 Zero-Shot Dual-Contract Causal Attributor (Group B Jump-Only vs Group C Ours-Full).

Combines:
  - ``StageBinder`` (API-grounded AST stage decomposition + static Def-Use dataflow edges)
  - ``ZeroShotContractSynthesizer`` (pre-trace LLM synthesis of Completion & Readiness predicates)
  - ``ZeroShotContractEvaluator`` (safe metric DSL + VLM keyframe VQA + CEGAR Escape Synthesis)
  - Backward Causal Tracing across Physical Readiness edges and AST Dataflow edges.
"""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.attributor import AttributionReport, _build_verifiable_hypothesis
from step0_attribution.core.loader import LoadedRun
from step0_attribution.core.stage_binder import PlannedStage, StageBinder

from .llm_backends import LLMBackend
from .stage_features import extract_all_stage_features
from .zero_shot_contracts import ZeroShotContractEvaluator, ZeroShotContractSynthesizer


class ZeroShotCausalAttributor:
    """Runs Group B (``Ours-ZeroShot-JumpOnly``) and Group C (``Ours-ZeroShot-Full``)."""

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend
        self.binder = StageBinder()
        self.synthesizer = ZeroShotContractSynthesizer(backend=backend)
        self.evaluator = ZeroShotContractEvaluator(backend=backend)

    def diagnose(
        self,
        run: LoadedRun,
        *,
        enable_readiness_and_dag: bool = True,
        enable_escape_refinement: bool = True,
        dev_task_success: bool | None = None,
    ) -> AttributionReport:
        method_name = (
            "GroupC_Ours_ZeroShot_Full"
            if (enable_readiness_and_dag and enable_escape_refinement)
            else "GroupB_Ours_ZeroShot_JumpOnly"
        )

        # Stage 0 runtime / sandbox crash before first public API call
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
                    "Remove restricted `import` / forbidden AST construct at lines 1-5 (use `** 0.5` instead of `math.sqrt`). "
                    "Expected observable shift: `program_ok -> True` and `S1_perceive` executes >=1 public API call."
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
                verifiable_fix_hypothesis="Fix syntax error so AST stage decomposition succeeds.",
            )

        # 1) Zero-shot pre-trace contract synthesis (cached by program SHA256; never sees trace!)
        specs = self.synthesizer.synthesize(
            task_language=run.task_language,
            stages=stages,
            program_source=run.program_source,
            include_readiness=enable_readiness_and_dag,
        )

        # 2) Runtime trace alignment & task-agnostic StageMetrics extraction
        self.binder.align_calls_to_stages(stages, run.top_calls)
        features = extract_all_stage_features(run, stages)

        # 3) Multimodal 4-state contract evaluation
        evals = self.evaluator.evaluate_episode(
            run=run,
            stages=stages,
            features=features,
            specs=specs,
        )

        # 4) CEGAR Contract Escape Refinement (dev seeds only when all stages == SAT yet dev_task_success == False)
        escape_triggered = False
        any_not_reached = any(s.execution_state == "NOT_REACHED" for s in stages)
        any_comp_violated = any(evals[s.stage_id].completion_status == "VIOLATED" for s in stages)
        if (
            enable_escape_refinement
            and not any_not_reached
            and not any_comp_violated
            and dev_task_success is False
        ):
            esc_pred = self.evaluator.synthesize_escape_predicate(
                run=run,
                stages=stages,
                features=features,
                evals=evals,
            )
            if esc_pred is not None:
                escape_triggered = True

        stage_rows: list[dict[str, Any]] = [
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

        compound_phases: list[str] = []
        for s in stages:
            ev = evals[s.stage_id]
            if ev.completion_status == "VIOLATED" or (
                enable_readiness_and_dag and ev.readiness_status == "VIOLATED"
            ):
                if s.phase not in compound_phases:
                    compound_phases.append(s.phase)

        # 5) First explicit symptom stage s_star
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
                decisive_evidence="All zero-shot Stage Completion contracts satisfied (post-termination cleanup ignored).",
                verifiable_fix_hypothesis="none",
                stage_table=stage_rows,
            )

        # Case A: Early gate abort before s_star
        if s_star.execution_state == "NOT_REACHED":
            if not enable_readiness_and_dag:
                return AttributionReport(
                    method=method_name,
                    has_fault=True,
                    symptom_phase=s_star.phase,
                    root_cause_phase=s_star.phase,
                    root_cause_stage_id=s_star.stage_id,
                    root_cause_lines=s_star.primary_line_span,
                    detected_fault_phases=[s_star.phase],
                    contract_escape_triggered=escape_triggered,
                    decisive_evidence=f"{s_star.stage_id} was NOT_REACHED (0 calls).",
                    verifiable_fix_hypothesis=f"Inspect {s_star.stage_id}.",
                    stage_table=stage_rows,
                )
            gate_st = stages[max(0, s_star.index - 1)]
            gate_ev = evals[gate_st.stage_id]
            return AttributionReport(
                method=method_name,
                has_fault=True,
                symptom_phase=s_star.phase,
                root_cause_phase=gate_st.phase,
                root_cause_stage_id=gate_st.stage_id,
                root_cause_lines=gate_st.primary_line_span,
                detected_fault_phases=compound_phases or [gate_st.phase],
                contract_escape_triggered=escape_triggered,
                decisive_evidence="; ".join(p.evidence_summary for p in gate_ev.predicates),
                verifiable_fix_hypothesis=_build_verifiable_hypothesis(gate_st, s_star, gate_ev),
                stage_table=stage_rows,
            )

        # Group B (Jump-Only): stop at s_star
        if not enable_readiness_and_dag:
            s_ev = evals[s_star.stage_id]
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
                    p.evidence_summary for p in s_ev.predicates if p.status == "VIOLATED"
                ),
                verifiable_fix_hypothesis=_build_verifiable_hypothesis(s_star, s_star, s_ev),
                stage_table=stage_rows,
            )

        # Group C (Ours-Full): Backward Causal Tracing across Physical Readiness + AST Dataflow DAG
        suspect_ancestors: list[tuple[PlannedStage, str]] = []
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

        check_targets = [s_star] + [sa for sa, _ in suspect_ancestors]
        for tgt in check_targets:
            for anc_id, shared_vars in tgt.dataflow_in.items():
                anc_st = next((x for x in stages if x.stage_id == anc_id), None)
                if anc_st is not None and evals[anc_id].has_violation_or_low_margin():
                    suspect_ancestors.append(
                        (anc_st, f"ast_dataflow({anc_id} --{shared_vars}--> {tgt.stage_id})")
                    )

        if suspect_ancestors:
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
            stage_table=stage_rows,
        )
