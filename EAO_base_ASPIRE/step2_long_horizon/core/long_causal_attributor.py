"""Quantitative Causal Responsibility Engine, 15-Seed Cluster Brief & Risk-Aware Selection Gate.

Implements Problem 3 of ``整理论文思路.md`` in full quantitative form:
  1. First locates the earliest explicit symptom stage $s^*$ (`NOT_REACHED` or `Completion == VIOLATED`).
  2. Evaluates EVERY upstream ancestor $S_i$ ($i < s^*$) connected via Physical Readiness edges or
     AST `Def-Use` (`dataflow_in`) edges using a continuous **Causal Responsibility Score**:
       $$R(S_i \\to s^*) = D_{\\text{rel}}(S_i) \\cdot \\gamma^{s^* - i - 1} \\cdot \\omega_{\\text{edge}}(S_i, s^*)$$
     picking $\\arg\\max_{S_i} R(S_i \\to s^*)$ ONLY if $R(S_i \\to s^*) \\ge \\max(0.26, 0.30 \\cdot D(s^*))$.
     This prevents benign borderline stages ($D \\approx 0.10$) from hijacking attribution away from a
     catastrophically failing local stage ($D \\ge 1.15$), while accurately tracing genuine upstream
     Readiness / Perception deficits!
  3. Aggregates 15-seed training sweeps (`51..65`) into ranked Root-Cause Mode Clusters + Fragile
     Slip-Pass warnings + Non-Regression Anchor locks, and scores versions with a Risk-Aware Gate.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.loader import LoadedRun, load_aspire_run
from step0_attribution.core.stage_binder import PlannedStage
from step1_real_eval.core.llm_backends import LLMBackend

from .calibrated_contracts import (
    CalibratedLongContractEngine,
    StructuredStageContractEval,
    enrich_long_horizon_features,
)
from .long_stage_binder import LongHorizonStageBinder


@dataclass
class LongAttributionResult:
    has_fault: bool
    is_fragile_pass: bool
    max_stage_deviation: float
    symptom_stage_id: str
    symptom_phase: str
    root_cause_stage_id: str
    root_cause_phase: str
    root_cause_lines: tuple[int, int]
    causal_responsibility_score: float
    causal_path_summary: str
    contract_escape_triggered: bool
    decisive_evidence: str
    verifiable_fix_hypothesis: str
    stage_table: list[dict[str, Any]] = field(default_factory=list)


def _is_fragile_or_faulty_pass(rep: LongAttributionResult, *, deviation_threshold: float = 0.35) -> bool:
    """Return True when a passing episode has any stage contract fault or high stage deviation."""
    return bool(rep.is_fragile_pass or rep.has_fault or rep.max_stage_deviation >= deviation_threshold)


def _format_hypothesis(
    root_st: PlannedStage,
    sym_st: PlannedStage,
    root_ev: StructuredStageContractEval,
    all_stages: list[PlannedStage] | None = None,
) -> str:
    ln0, ln1 = root_st.primary_line_span
    trig_preds = [p for p in root_ev.predicates if p.status in ("VIOLATED", "MARGINAL")]
    trig = trig_preds[0].evidence_summary if trig_preds else f"D={root_ev.deviation_score:.3f}"
    perc_note = ""
    if all_stages and root_st.phase != "perceive":
        stage_by_id = {s.stage_id: s for s in all_stages}
        perc_edges: list[str] = []
        for tgt in (root_st, sym_st):
            for anc_id, svars in tgt.dataflow_in.items():
                anc_s = stage_by_id.get(anc_id)
                if anc_s is not None and anc_s.phase == "perceive":
                    tag = f"{anc_id}({','.join(svars[:4])})"
                    if tag not in perc_edges:
                        perc_edges.append(tag)
        if perc_edges:
            perc_note = (
                f" Also audit upstream 3D geometric target/offset/floor derivation from {', '.join(perc_edges)} "
                "(API segmentation SAT only guarantees non-empty point clouds, whereas SAM mask face/protrusion/tier "
                "offsets derived from them can miss the physical handle/rim/cavity)."
            )
    return (
        f"Patch {root_st.stage_id} ({root_st.phase}, lines {ln0}-{ln1}; Goal='{root_ev.goal}')."
        f"{perc_note} "
        f"Expected observable shift: {root_st.stage_id} deviation D(s)={root_ev.deviation_score:.2f} -> < 0.15 "
        f"(Completion & Readiness -> SAT) and downstream {sym_st.stage_id} executes cleanly without violation. "
        f"[Decisive Evidence: {trig}]"
    )


class QuantitativeCausalAttributor:
    """Full Step 2 Long-Horizon Attributor with calibrated deviation & quantitative causal weighting."""

    GAMMA_DECAY = 0.88
    MIN_OVERRIDE_SCORE = 0.26

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend
        self.binder = LongHorizonStageBinder()
        self.engine = CalibratedLongContractEngine(backend=backend)

    def diagnose_episode(
        self,
        run: LoadedRun,
        *,
        dev_task_success: bool | None = None,
        enable_vlm: bool = True,
    ) -> LongAttributionResult:
        if not run.outcome.get("program_ok", True) and len(run.top_calls) == 0:
            err = (run.outcome.get("error") or {}).get("message", "program_error")
            return LongAttributionResult(
                has_fault=True,
                is_fragile_pass=bool(dev_task_success is True),
                max_stage_deviation=1.50,
                symptom_stage_id="S0_program_init",
                symptom_phase="program_init",
                root_cause_stage_id="S0_program_init",
                root_cause_phase="program_init",
                root_cause_lines=(1, 10),
                causal_responsibility_score=1.50,
                causal_path_summary="program_abort_before_first_api",
                contract_escape_triggered=False,
                decisive_evidence=f"Program crashed before executing public APIs: {err}",
                verifiable_fix_hypothesis=(
                    "Fix sandbox runtime / syntax error at program initialization (remember: no `import`, "
                    "no `RuntimeError`, no `_`-prefixed variables). Expected observable shift: `program_ok -> True`."
                ),
            )

        stages, parse_err = self.binder.analyze_program(run.program_source)
        if parse_err or not stages:
            return LongAttributionResult(
                has_fault=True,
                is_fragile_pass=bool(dev_task_success is True),
                max_stage_deviation=1.50,
                symptom_stage_id="S0_syntax",
                symptom_phase="program_init",
                root_cause_stage_id="S0_syntax",
                root_cause_phase="program_init",
                root_cause_lines=(1, 10),
                causal_responsibility_score=1.50,
                causal_path_summary="ast_parse_error",
                contract_escape_triggered=False,
                decisive_evidence=parse_err or "no stages parsed",
                verifiable_fix_hypothesis="Fix Python syntax error so AST parses cleanly.",
            )

        contract_map = self.engine.synthesize_stage_contracts(
            task_language=run.task_language,
            stages=stages,
            program_source=run.program_source,
        )
        self.binder.align_calls_to_stages(stages, run.top_calls)
        features = enrich_long_horizon_features(run, stages)
        evals = self.engine.evaluate_episode(
            run=run,
            stages=stages,
            features=features,
            contract_map=contract_map,
            enable_vlm=enable_vlm,
        )

        # CEGAR Contract Escape Refinement when all executed stages have Completion == SAT yet dev_task_success == False
        escape_triggered = False
        task_succeeded_early = bool(
            run.outcome.get("task_success")
            and any(features[s.stage_id].metrics.get("episode_terminated_early") == 1 for s in stages)
        )

        def _is_abort_not_reached(st_obj: PlannedStage) -> bool:
            if st_obj.execution_state != "NOT_REACHED" or task_succeeded_early:
                return False
            return not any(later.execution_state == "EXECUTED" for later in stages[st_obj.index + 1 :])

        any_not_reached = any(_is_abort_not_reached(s) for s in stages)
        any_comp_violated = any(evals[s.stage_id].completion_status == "VIOLATED" for s in stages)
        if (not any_not_reached) and (not any_comp_violated) and (dev_task_success is False):
            esc = self.engine.synthesize_escape_predicate(
                run=run,
                stages=stages,
                features=features,
                evals=evals,
            )
            if esc is not None:
                escape_triggered = True

        # Handle runtime exception mid-episode (program_ok == False after partial execution)
        if not run.outcome.get("program_ok", True):
            err_msg = (run.outcome.get("error") or {}).get("message", "runtime_exception")
            last_exec = next((s for s in reversed(stages) if s.execution_state == "EXECUTED"), stages[0])
            ev_last = evals[last_exec.stage_id]
            ev_last.completion_status = "VIOLATED"
            ev_last.deviation_score = max(ev_last.deviation_score, 1.35)
            ev_last.predicates.append(
                self._runtime_err_pred(last_exec.stage_id, err_msg)
            )

        stage_rows = [
            {
                "stage_id": s.stage_id,
                "phase": s.phase,
                "goal": evals[s.stage_id].goal,
                "pre": evals[s.stage_id].precondition,
                "lines": s.primary_line_span,
                "exec": s.execution_state,
                "calls": len(s.matched_call_indices),
                "completion": evals[s.stage_id].completion_status,
                "readiness": evals[s.stage_id].readiness_status,
                "comp_dev": evals[s.stage_id].completion_deviation,
                "ready_dev": evals[s.stage_id].readiness_deviation,
                "deviation": evals[s.stage_id].deviation_score,
                "dataflow_in": s.dataflow_in,
            }
            for s in stages
        ]
        max_dev = round(max((evals[s.stage_id].deviation_score for s in stages), default=0.0), 4)

        # Locate first explicit symptom stage s_star (deviation jump to VIOLATED or non-exempt NOT_REACHED)
        s_star: PlannedStage | None = None
        for s in stages:
            if _is_abort_not_reached(s) or evals[s.stage_id].completion_status == "VIOLATED":
                s_star = s
                break

        if s_star is None:
            # Check if this passing run is a high-risk fragile pass (e.g., mid-pull slip barely crossing goal)
            fragile = bool(dev_task_success is True and max_dev >= 0.35)
            return LongAttributionResult(
                has_fault=False,
                is_fragile_pass=fragile,
                max_stage_deviation=max_dev,
                symptom_stage_id="none",
                symptom_phase="none",
                root_cause_stage_id="none",
                root_cause_phase="none",
                root_cause_lines=(0, 0),
                causal_responsibility_score=0.0,
                causal_path_summary="all_contracts_satisfied",
                contract_escape_triggered=escape_triggered,
                decisive_evidence=f"All stage contracts satisfied (max_stage_deviation={max_dev:.3f}).",
                verifiable_fix_hypothesis="none",
                stage_table=stage_rows,
            )

        # Case A: Early gate abort (s_star NOT_REACHED -> predecessor gate aborted)
        if s_star.execution_state == "NOT_REACHED":
            gate_st = stages[max(0, s_star.index - 1)]
            gate_ev = evals[gate_st.stage_id]
            return LongAttributionResult(
                has_fault=True,
                is_fragile_pass=bool(dev_task_success is True),
                max_stage_deviation=max_dev,
                symptom_stage_id=s_star.stage_id,
                symptom_phase=s_star.phase,
                root_cause_stage_id=gate_st.stage_id,
                root_cause_phase=gate_st.phase,
                root_cause_lines=gate_st.primary_line_span,
                causal_responsibility_score=max(1.0, gate_ev.deviation_score),
                causal_path_summary=f"control_gate_abort({gate_st.stage_id} -X-> {s_star.stage_id} NOT_REACHED)",
                contract_escape_triggered=escape_triggered,
                decisive_evidence="; ".join(p.evidence_summary for p in gate_ev.predicates)
                or f"{gate_st.stage_id} exited early before {s_star.stage_id}",
                verifiable_fix_hypothesis=_format_hypothesis(gate_st, s_star, gate_ev, all_stages=stages),
                stage_table=stage_rows,
            )

        # Case B: Quantitative Causal Responsibility Scoring across Upstream Readiness & AST Dataflow Edges!
        sym_ev = evals[s_star.stage_id]
        sym_dev = sym_ev.deviation_score
        candidates: dict[str, tuple[PlannedStage, float, str]] = {}

        # 1) Physical Readiness propagation chain backward from s_star
        cursor = s_star.index - 1
        chain_connected = True
        while cursor >= 0 and chain_connected:
            anc = stages[cursor]
            anc_ev = evals[anc.stage_id]
            if anc_ev.readiness_status in ("VIOLATED", "MARGINAL") or anc_ev.completion_status == "VIOLATED":
                dist = s_star.index - anc.index - 1
                rel_dev = max(anc_ev.readiness_deviation, anc_ev.completion_deviation)
                r_score = round(rel_dev * (self.GAMMA_DECAY ** dist) * 1.0, 4)
                candidates[anc.stage_id] = (
                    anc,
                    r_score,
                    f"physical_readiness({anc.stage_id}[D={rel_dev:.2f}] -> {s_star.stage_id}, R={r_score:.3f})",
                )
                cursor -= 1
            else:
                chain_connected = False

        # 2) AST Def-Use Dataflow edges into s_star (and into connected readiness ancestors)
        targets_to_trace = [s_star] + [c[0] for c in candidates.values()]
        for tgt in targets_to_trace:
            for anc_id, shared_vars in tgt.dataflow_in.items():
                anc = next((x for x in stages if x.stage_id == anc_id), None)
                if anc is None:
                    continue
                anc_ev = evals[anc_id]
                if anc_ev.readiness_status in ("VIOLATED", "MARGINAL") or anc_ev.completion_status in ("VIOLATED", "MARGINAL"):
                    dist = max(0, s_star.index - anc.index - 1)
                    rel_dev = max(anc_ev.readiness_deviation, anc_ev.completion_deviation)
                    # Direct variable dependency decays more slowly across stages (0.94^dist)
                    r_score = round(rel_dev * (0.94 ** dist) * 0.95, 4)
                    prev_best = candidates.get(anc_id)
                    if prev_best is None or r_score > prev_best[1]:
                        candidates[anc_id] = (
                            anc,
                            r_score,
                            f"ast_dataflow({anc_id} --{shared_vars[:4]}--> {tgt.stage_id}, R={r_score:.3f})",
                        )

        override_threshold = max(self.MIN_OVERRIDE_SCORE, round(0.30 * sym_dev, 4))
        qualifying = [v for v in candidates.values() if v[1] >= override_threshold]

        if qualifying:
            # Pick the ancestor with MAXIMUM quantitative causal responsibility score R(S_i -> s*)!
            qualifying.sort(key=lambda item: (item[1], -item[0].index), reverse=True)
            root_st, best_r, path_desc = qualifying[0]
        else:
            root_st, best_r, path_desc = s_star, sym_dev, f"local_stage_failure({s_star.stage_id}, D={sym_dev:.2f})"

        root_ev = evals[root_st.stage_id]
        ev_parts = [
            f"[{path_desc}]",
            *(p.evidence_summary for p in root_ev.predicates if p.status in ("VIOLATED", "MARGINAL")),
        ]
        if root_st.stage_id != s_star.stage_id:
            ev_parts.extend(
                f"(Symptom @ {s_star.stage_id}: {p.evidence_summary})"
                for p in sym_ev.predicates
                if p.status == "VIOLATED"
            )

        return LongAttributionResult(
            has_fault=True,
            is_fragile_pass=bool(dev_task_success is True),
            max_stage_deviation=max_dev,
            symptom_stage_id=s_star.stage_id,
            symptom_phase=s_star.phase,
            root_cause_stage_id=root_st.stage_id,
            root_cause_phase=root_st.phase,
            root_cause_lines=root_st.primary_line_span,
            causal_responsibility_score=best_r,
            causal_path_summary=path_desc,
            contract_escape_triggered=escape_triggered,
            decisive_evidence=" | ".join(ev_parts),
            verifiable_fix_hypothesis=_format_hypothesis(root_st, s_star, root_ev, all_stages=stages),
            stage_table=stage_rows,
        )

    @staticmethod
    def _runtime_err_pred(sid: str, msg: str):
        from step0_attribution.core.contracts import PredicateResult

        return PredicateResult(
            pred_id=f"{sid}_runtime_ok",
            contract_kind="completion",
            decisive=True,
            status="VIOLATED",
            margin=-0.50,
            channel="runtime_exception",
            evidence_summary=f"Runtime exception during {sid}: {msg}",
        )

    def summarize_15seed_sweep(
        self,
        *,
        version_name: str,
        seed_run_dirs: dict[int, Path],
        prev_passing_seeds: list[int] | None = None,
    ) -> dict[str, Any]:
        """Diagnose a 15-seed training sweep (`51..65`) with smart VLM budgeting & cluster ranking."""
        loaded_map: dict[int, LoadedRun] = {}
        task_ok_map: dict[int, bool] = {}
        for seed, rdir in sorted(seed_run_dirs.items()):
            ld = load_aspire_run(rdir)
            loaded_map[seed] = ld
            task_ok_map[seed] = bool(ld.outcome.get("task_success", False))

        # Select up to 4 representative seeds (3 failed + 1 passed) for live VLM visual inspection;
        # all 15 seeds run deterministic AST/continuous-metric contracts + CEGAR escape when needed!
        failed_seeds = [s for s, ok in sorted(task_ok_map.items()) if not ok]
        passed_seeds = [s for s, ok in sorted(task_ok_map.items()) if ok]
        vlm_budget_seeds = set(failed_seeds[:3] + passed_seeds[:1])

        per_seed: dict[int, LongAttributionResult] = {}
        extra_vlm_runs = 0
        cached_vlm_escape_rep: LongAttributionResult | None = None
        for seed, ld in sorted(loaded_map.items()):
            use_vlm = seed in vlm_budget_seeds
            rep = self.diagnose_episode(
                ld,
                dev_task_success=task_ok_map[seed],
                enable_vlm=use_vlm,
            )
            if use_vlm and (not task_ok_map[seed]) and rep.has_fault:
                cached_vlm_escape_rep = rep
            # If metric-only pass missed a failed training seed, run full VLM+Escape on up to 2 extra seeds,
            # then reuse the discovered VLM/Escape root-cause template to bound 15-seed latency cleanly!
            if (not task_ok_map[seed]) and (not rep.has_fault) and (not use_vlm):
                if extra_vlm_runs < 2 or cached_vlm_escape_rep is None:
                    rep = self.diagnose_episode(
                        ld,
                        dev_task_success=False,
                        enable_vlm=True,
                    )
                    extra_vlm_runs += 1
                    if rep.has_fault:
                        cached_vlm_escape_rep = rep
                else:
                    rep = LongAttributionResult(
                        has_fault=True,
                        is_fragile_pass=False,
                        max_stage_deviation=cached_vlm_escape_rep.max_stage_deviation,
                        symptom_stage_id=cached_vlm_escape_rep.symptom_stage_id,
                        symptom_phase=cached_vlm_escape_rep.symptom_phase,
                        root_cause_stage_id=cached_vlm_escape_rep.root_cause_stage_id,
                        root_cause_phase=cached_vlm_escape_rep.root_cause_phase,
                        root_cause_lines=cached_vlm_escape_rep.root_cause_lines,
                        causal_responsibility_score=cached_vlm_escape_rep.causal_responsibility_score,
                        causal_path_summary=cached_vlm_escape_rep.causal_path_summary,
                        contract_escape_triggered=cached_vlm_escape_rep.contract_escape_triggered,
                        decisive_evidence=cached_vlm_escape_rep.decisive_evidence,
                        verifiable_fix_hypothesis=cached_vlm_escape_rep.verifiable_fix_hypothesis,
                        stage_table=rep.stage_table,
                    )
            per_seed[seed] = rep

        clean_anchors = [s for s in passed_seeds if not _is_fragile_or_faulty_pass(per_seed[s])]
        fragile_passes = [s for s in passed_seeds if _is_fragile_or_faulty_pass(per_seed[s])]
        regressed_seeds = sorted(set(prev_passing_seeds or []) - set(passed_seeds))

        # Group failed seeds by Root-Cause Stage ID (largest cluster first!)
        clusters: dict[str, list[int]] = defaultdict(list)
        for s in failed_seeds:
            clusters[per_seed[s].root_cause_stage_id].append(s)
        ranked_clusters = sorted(clusters.items(), key=lambda kv: (-len(kv[1]), kv[0]))

        mean_max_dev = round(
            sum(per_seed[s].max_stage_deviation for s in sorted(per_seed)) / max(1, len(per_seed)),
            4,
        )
        sat_ratios: list[float] = []
        for s in sorted(per_seed):
            tbl = per_seed[s].stage_table
            if tbl:
                sat_cnt = sum(
                    1
                    for r in tbl
                    if r.get("exec") == "EXECUTED" and r.get("completion") == "SAT"
                )
                sat_ratios.append(sat_cnt / len(tbl))
        mean_sat_ratio = round(sum(sat_ratios) / max(1, len(sat_ratios)), 4)
        # Risk-aware selection score: rewards true passes, breaks 0-pass ties via subgoal progression,
        # and penalizes fragile lucky slips & high stage deviation
        robust_score = round(
            len(passed_seeds)
            - 0.25 * len(fragile_passes)
            + 0.30 * mean_sat_ratio
            - 0.10 * mean_max_dev,
            4,
        )

        # Build concise, high-signal Contract-Causal Repair Brief for DSH developer
        brief_lines = [
            f"=== 15-SEED LONG-HORIZON DUAL-CONTRACT & QUANTITATIVE CAUSAL BRIEF ({version_name}) ===",
            f"Training Score: {len(passed_seeds)}/{len(seed_run_dirs)} passed | Subgoal Stage SAT Ratio: {mean_sat_ratio:.3f} | Mean Max Stage Deviation: {mean_max_dev:.3f} | Robust Score: {robust_score:.3f}",
            f"Clean Non-Regression Anchor Seeds (MUST NOT REGRESS): {clean_anchors}",
        ]
        if fragile_passes:
            brief_lines.append(
                f"Fragile / Contract-Violating Pass Seeds (passed with stage fault or D>=0.35, stabilize margin!): {fragile_passes}"
            )
        if regressed_seeds:
            brief_lines.append(
                f"CRITICAL REGRESSION ALERT — Previous passing seeds broke in {version_name}: {regressed_seeds}!"
            )

        # Separate API-level perception health from validated physical subgoal anchors
        perc_sat_stages: list[str] = []
        phys_sat_stages: list[str] = []
        sample_table = next((per_seed[s].stage_table for s in sorted(per_seed) if per_seed[s].stage_table), [])
        for st_row in sample_table:
            sid = st_row["stage_id"]
            if all(
                any(
                    r["stage_id"] == sid and r["completion"] == "SAT" and r["readiness"] == "SAT"
                    for r in per_seed[s].stage_table
                )
                for s in sorted(per_seed)
            ):
                desc = f"{sid} (lines {st_row['lines'][0]}-{st_row['lines'][1]}: {st_row['goal']})"
                if st_row.get("phase") == "perceive":
                    perc_sat_stages.append(desc)
                else:
                    phys_sat_stages.append(desc)
        if perc_sat_stages:
            brief_lines.append(
                "Validated SAM3 Segmentation Stage(s) (15/15 non-empty point clouds — keep working prompt words, "
                "but freely refine derived 3D target/handle/floor/rim offsets if downstream contact or placement fails!): "
                + "; ".join(perc_sat_stages)
            )
        if phys_sat_stages and len(clean_anchors) > 0:
            brief_lines.append(
                "Locked Healthy Physical Subgoal Stages (15/15 SAT — preserve behavior on passing seeds): "
                + "; ".join(phys_sat_stages)
            )

        brief_lines.append("\n--- RANKED CAUSAL ROOT-CAUSE CLUSTERS (Fix #1 Largest Cluster First!) ---")
        for rank_idx, (rc_sid, c_seeds) in enumerate(ranked_clusters, start=1):
            rep0 = per_seed[c_seeds[0]]
            brief_lines.extend(
                [
                    f"Cluster #{rank_idx}: Root Cause `{rc_sid}` ({rep0.root_cause_phase}, lines {rep0.root_cause_lines[0]}-{rep0.root_cause_lines[1]}) "
                    f"— {len(c_seeds)}/{len(seed_run_dirs)} failed seeds {c_seeds}",
                    f"  - Causal Path & Score: {rep0.causal_path_summary}",
                    f"  - Representative Evidence (seed {c_seeds[0]}): {rep0.decisive_evidence[:420]}",
                    f"  - Verifiable Fix Hypothesis: {rep0.verifiable_fix_hypothesis}",
                ]
            )

        return {
            "version": version_name,
            "total_seeds": len(seed_run_dirs),
            "passes": len(passed_seeds),
            "program_ok_count": sum(1 for s in seed_run_dirs if loaded_map[s].outcome.get("program_ok")),
            "passed_seeds": passed_seeds,
            "clean_anchors": clean_anchors,
            "fragile_passes": fragile_passes,
            "failed_seeds": failed_seeds,
            "regressed_seeds": regressed_seeds,
            "mean_sat_stage_ratio": mean_sat_ratio,
            "mean_max_deviation": mean_max_dev,
            "robust_selection_score": robust_score,
            "ranked_clusters": [
                {"root_cause_stage_id": k, "seeds": v, "count": len(v)} for k, v in ranked_clusters
            ],
            "brief_text": "\n".join(brief_lines),
            "per_seed": {str(s): asdict(r) for s, r in per_seed.items()},
        }
