"""Step 1A Benchmark Runner: Zero-Shot LLM/VLM Dual-Contract Attribution vs Vanilla LLM Baseline.

Evaluates three controlled groups using the **exact same LLM/VLM backend**:
  - ``GroupA_Vanilla_LLM``: Flat source + trace + keyframes fed directly to the LLM/VLM (blinded to task_success)
  - ``GroupB_ZeroShot_JumpOnly``: StageBinder + Pre-trace LLM Completion contracts (first-jump attribution)
  - ``GroupC_ZeroShot_Full``: StageBinder + Pre-trace LLM Completion & Readiness contracts + CEGAR Escape + Causal DAG

Usage:
  # Auto-detect DSH headless (on 172.130.0.5) or OpenAI/Gemini HTTP or offline CI rehearsal:
  python step1_real_eval/run_step1_eval.py --backend auto
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.attributor import AttributionReport
from step0_attribution.core.loader import load_aspire_run
from step0_attribution.core.stage_binder import StageBinder
from step1_real_eval.core.causal_attributor_v1 import ZeroShotCausalAttributor
from step1_real_eval.core.llm_backends import create_auto_backend
from step1_real_eval.core.vanilla_llm_baseline import VanillaLLMFlatBaseline
from step1_real_eval.remote_campaign_manifest import resolve_dataset_rubric


def has_verifiable_shift_spec(hypothesis: str) -> bool:
    return "Expected observable shift:" in hypothesis and "lines " in hypothesis


def run_evaluation(backend_mode: str = "auto", limit: int | None = None, workers: int = 1) -> dict[str, Any]:
    cache_dir = ROOT / "cache" / "llm_cache"
    backend = create_auto_backend(preferred=backend_mode, cache_dir=cache_dir)
    dataset_label, rubric = resolve_dataset_rubric()
    if limit is not None and limit > 0:
        rubric = rubric[:limit]

    vanilla = VanillaLLMFlatBaseline(backend=backend)
    causal = ZeroShotCausalAttributor(backend=backend)
    binder = StageBinder()

    print(f"[Step 1A] Backend: {backend.backend_name} (real_model={backend.is_real_model}, workers={workers})")
    print(f"[Step 1A] Dataset: {dataset_label}", flush=True)

    # Pre-warm zero-shot program-level contracts once per unique program SHA256 before parallel episode eval
    seen_progs: set[str] = set()
    for item in rubric:
        loaded = load_aspire_run(Path(item["run_dir"]))
        if not loaded.program_source.strip():
            continue
        stages_pre, err_pre = binder.analyze_program(loaded.program_source)
        if err_pre or not stages_pre:
            continue
        prog_key = f"{loaded.task_language}::{hash(loaded.program_source)}"
        if prog_key not in seen_progs:
            seen_progs.add(prog_key)
            causal.synthesizer.synthesize(
                task_language=loaded.task_language,
                stages=stages_pre,
                program_source=loaded.program_source,
                include_readiness=False,
            )
            causal.synthesizer.synthesize(
                task_language=loaded.task_language,
                stages=stages_pre,
                program_source=loaded.program_source,
                include_readiness=True,
            )
    print(f"[Step 1A] Pre-synthesized zero-shot stage contracts for {len(seen_progs)} unique programs.", flush=True)

    def eval_single(idx_and_item: tuple[int, dict[str, Any]]) -> tuple[int, dict[str, Any]]:
        idx, item = idx_and_item
        ep_id = item["episode_id"]
        run_dir = Path(item["run_dir"])
        local_binder = StageBinder()
        loaded = load_aspire_run(run_dir)
        dummy_stages, _ = local_binder.analyze_program(loaded.program_source)
        is_dev = bool(item.get("is_dev_seed", True))
        dev_task_ok = bool(loaded.outcome.get("task_success", False)) if is_dev else None

        rep_a: AttributionReport = vanilla.diagnose(loaded, dummy_stages)
        rep_b: AttributionReport = causal.diagnose(
            loaded,
            enable_readiness_and_dag=False,
            enable_escape_refinement=False,
            dev_task_success=None,
        )
        rep_c: AttributionReport = causal.diagnose(
            loaded,
            enable_readiness_and_dag=True,
            enable_escape_refinement=True,
            dev_task_success=dev_task_ok,
        )

        gt_fault = bool(item["gt_has_fault"])
        gt_root = str(item["gt_root_cause_phase"])
        gt_compound = set(item.get("gt_compound_phases") or [])

        def score_one(rep: AttributionReport) -> dict[str, Any]:
            detect_ok = rep.has_fault == gt_fault
            if not gt_fault:
                root_hit = not rep.has_fault
                comp_rec = 1.0 if not rep.has_fault else 0.0
                verifiable = True
            else:
                root_hit = rep.has_fault and (rep.root_cause_phase == gt_root)
                pred_set = set(rep.detected_fault_phases)
                comp_rec = len(pred_set & gt_compound) / len(gt_compound) if gt_compound else 1.0
                verifiable = rep.has_fault and has_verifiable_shift_spec(rep.verifiable_fix_hypothesis)
            return {
                "detect_correct": detect_ok,
                "false_positive": (not gt_fault) and rep.has_fault,
                "false_negative": gt_fault and (not rep.has_fault),
                "root_cause_hit": root_hit,
                "compound_recall": round(comp_rec, 4),
                "verifiable_spec": verifiable,
                "report": asdict(rep),
            }

        sa, sb, sc = score_one(rep_a), score_one(rep_b), score_one(rep_c)
        print(
            f"  [{idx:02d}/{len(rubric):02d}] {ep_id}: GT={gt_root if gt_fault else 'HEALTHY'} | "
            f"A={'HIT' if sa['root_cause_hit'] else 'MISS'}({rep_a.root_cause_phase}) | "
            f"B={'HIT' if sb['root_cause_hit'] else 'MISS'}({rep_b.root_cause_phase}) | "
            f"C={'HIT' if sc['root_cause_hit'] else 'MISS'}({rep_c.root_cause_phase})",
            flush=True,
        )
        return idx, {
            "episode_id": ep_id,
            "suite": item["suite"],
            "is_dev_seed": is_dev,
            "gt_has_fault": gt_fault,
            "gt_fault_type": item["gt_fault_type"],
            "gt_symptom_phase": item["gt_symptom_phase"],
            "gt_root_cause_phase": gt_root,
            "gt_compound_phases": list(gt_compound),
            "GroupA_Vanilla_LLM": sa,
            "GroupB_ZeroShot_JumpOnly": sb,
            "GroupC_ZeroShot_Full": sc,
        }

    indexed_results: list[tuple[int, dict[str, Any]]] = []
    if workers <= 1:
        for pair in enumerate(rubric, start=1):
            indexed_results.append(eval_single(pair))
    else:
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futs = [pool.submit(eval_single, pair) for pair in enumerate(rubric, start=1)]
            for fut in as_completed(futs):
                indexed_results.append(fut.result())

    indexed_results.sort(key=lambda x: x[0])
    records: list[dict[str, Any]] = [r for _, r in indexed_results]

    faulty = [r for r in records if r["gt_has_fault"]]
    healthy = [r for r in records if not r["gt_has_fault"]]
    summary: dict[str, Any] = {}

    for key in ("GroupA_Vanilla_LLM", "GroupB_ZeroShot_JumpOnly", "GroupC_ZeroShot_Full"):
        summary[key] = {
            "fault_detection_acc": round(sum(1 for r in records if r[key]["detect_correct"]) / len(records), 4),
            "healthy_false_positive_rate": round(
                sum(1 for r in healthy if r[key]["false_positive"]) / len(healthy) if healthy else 0.0, 4
            ),
            "silent_escape_false_negative_rate": round(
                sum(1 for r in faulty if r[key]["false_negative"]) / len(faulty) if faulty else 0.0, 4
            ),
            "faulty_root_cause_hit_at_1": round(
                sum(1 for r in faulty if r[key]["root_cause_hit"]) / len(faulty) if faulty else 0.0, 4
            ),
            "overall_exact_verdict_acc": round(
                sum(1 for r in records if r[key]["root_cause_hit"]) / len(records), 4
            ),
            "compound_fault_phase_recall": round(
                sum(r[key]["compound_recall"] for r in faulty) / len(faulty) if faulty else 0.0, 4
            ),
            "verifiable_hypothesis_rate": round(
                sum(1 for r in faulty if r[key]["verifiable_spec"]) / len(faulty) if faulty else 0.0, 4
            ),
            "contract_escapes_caught": sum(
                1 for r in faulty if r[key]["report"]["contract_escape_triggered"]
            ),
        }

    payload = {
        "backend": backend.backend_name,
        "is_real_model": backend.is_real_model,
        "llm_live_calls": backend.calls_made,
        "llm_cache_hits": backend.cache_hits,
        "dataset": dataset_label,
        "episodes_evaluated": len(records),
        "faulty_episodes": len(faulty),
        "healthy_episodes": len(healthy),
        "summary": summary,
        "episodes": records,
    }

    out_dir = ROOT / "results"
    out_dir.mkdir(parents=True, exist_ok=True)
    suffix = "live" if backend.is_real_model else "rehearsal"
    json_path = out_dir / f"step1_comparison_{suffix}.json"
    md_path = out_dir / f"step1_report_{suffix}.md"
    json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    md_path.write_text(render_markdown(payload), encoding="utf-8")
    print(f"[Step 1A] Saved JSON -> {json_path}")
    print(f"[Step 1A] Saved Report -> {md_path}")
    return payload


def render_markdown(payload: dict[str, Any]) -> str:
    s = payload["summary"]
    a, b, c = s["GroupA_Vanilla_LLM"], s["GroupB_ZeroShot_JumpOnly"], s["GroupC_ZeroShot_Full"]
    mode_banner = (
        "LIVE MULTIMODAL LLM/VLM EVALUATION"
        if payload["is_real_model"]
        else "OFFLINE SCHEMA REHEARSAL (`MOCK_CI_ONLY` — awaiting remote SSH / API credentials for live VLM run)"
    )
    lines = [
        "# Step 1A Evaluation Report: De-Ruled Zero-Shot Dual-Contract Attribution",
        "",
        f"- **Execution Mode**: {mode_banner}",
        f"- **Model Backend**: `{payload['backend']}` (live calls={payload['llm_live_calls']}, cache hits={payload['llm_cache_hits']})",
        f"- **Dataset**: `{payload['dataset']}` ({payload['faulty_episodes']} faulty, {payload['healthy_episodes']} healthy)",
        "",
        "## 1. Controlled 3-Group Metrics (Same Model Backbone)",
        "",
        "| Metric | Group A (`Vanilla-LLM-Flat`) | Group B (`ZeroShot-JumpOnly`) | Group C (`ZeroShot-Ours-Full`) |",
        "|---|---:|---:|---:|",
        f"| Fault Detection Acc | {a['fault_detection_acc']*100:.1f}% | {b['fault_detection_acc']*100:.1f}% | **{c['fault_detection_acc']*100:.1f}%** |",
        f"| Healthy Episode FPR (Lower = Better) | {a['healthy_false_positive_rate']*100:.1f}% | {b['healthy_false_positive_rate']*100:.1f}% | **{c['healthy_false_positive_rate']*100:.1f}%** |",
        f"| Silent Escape FNR (Lower = Better) | {a['silent_escape_false_negative_rate']*100:.1f}% | {b['silent_escape_false_negative_rate']*100:.1f}% | **{c['silent_escape_false_negative_rate']*100:.1f}%** |",
        f"| **Faulty Root-Cause Hit@1** | {a['faulty_root_cause_hit_at_1']*100:.1f}% | {b['faulty_root_cause_hit_at_1']*100:.1f}% | **{c['faulty_root_cause_hit_at_1']*100:.1f}%** |",
        f"| **Overall Exact Verdict Acc** | {a['overall_exact_verdict_acc']*100:.1f}% | {b['overall_exact_verdict_acc']*100:.1f}% | **{c['overall_exact_verdict_acc']*100:.1f}%** |",
        f"| Compound Fault Phase Recall | {a['compound_fault_phase_recall']*100:.1f}% | {b['compound_fault_phase_recall']*100:.1f}% | **{c['compound_fault_phase_recall']*100:.1f}%** |",
        f"| Verifiable Fix Hypothesis Rate | {a['verifiable_hypothesis_rate']*100:.1f}% | {b['verifiable_hypothesis_rate']*100:.1f}% | **{c['verifiable_hypothesis_rate']*100:.1f}%** |",
        "",
        "## 2. Per-Episode Verdict Breakdown",
        "",
        "| Episode | Fault Archetype | GT Root | Group A (`Vanilla-LLM`) | Group B (`Jump-Only`) | Group C (`Ours-Full`) |",
        "|---|---|---|---|---|---|",
    ]
    for ep in payload["episodes"]:
        gt = ep["gt_root_cause_phase"] if ep["gt_has_fault"] else "HEALTHY"
        va = ep["GroupA_Vanilla_LLM"]["report"]["root_cause_phase"] if ep["GroupA_Vanilla_LLM"]["report"]["has_fault"] else "HEALTHY"
        vb = ep["GroupB_ZeroShot_JumpOnly"]["report"]["root_cause_phase"] if ep["GroupB_ZeroShot_JumpOnly"]["report"]["has_fault"] else "HEALTHY"
        vc = ep["GroupC_ZeroShot_Full"]["report"]["root_cause_phase"] if ep["GroupC_ZeroShot_Full"]["report"]["has_fault"] else "HEALTHY"
        ma = "PASS" if ep["GroupA_Vanilla_LLM"]["root_cause_hit"] else "MISS"
        mb = "PASS" if ep["GroupB_ZeroShot_JumpOnly"]["root_cause_hit"] else "MISS"
        mc = "PASS" if ep["GroupC_ZeroShot_Full"]["root_cause_hit"] else "MISS"
        lines.append(
            f"| `{ep['episode_id']}` | `{ep['gt_fault_type']}` | `{gt}` | `{va}` ({ma}) | `{vb}` ({mb}) | **`{vc}` ({mc})** |"
        )
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--backend", default="auto", choices=["auto", "dsh", "openai", "gemini", "mock"])
    parser.add_argument("--limit", type=int, default=None)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    run_evaluation(backend_mode=args.backend, limit=args.limit, workers=args.workers)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
