"""Step 0 Offline Attribution Comparison Runner (Group A vs Group B vs Group C).

Compares three attribution methods under strict blind isolation (no access to ground_truth_rubric.json
during diagnosis):
  - Group A: Vanilla ASPIRE Flat-Trace Baseline (no Stage contracts, scans flat API/outcome logs)
  - Group B: Ours Jump-Only Ablation (API-grounded Stages + Completion contract, no Readiness/DAG/Escape)
  - Group C: Ours Full (Completion + Readiness dual contracts + Escape Refinement + AST/Readiness Causal DAG)

Outputs:
  - results/step0_comparison.json
  - results/step0_report.md
"""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from core.attributor import AttributionReport, ContractCausalAttributor, VanillaAspireBaseline
from core.loader import load_aspire_run
from core.stage_binder import StageBinder


def has_verifiable_shift_spec(hypothesis: str) -> bool:
    return "Expected observable shift:" in hypothesis and "lines " in hypothesis


def evaluate_all() -> dict[str, Any]:
    rubric_path = ROOT / "data" / "ground_truth_rubric.json"
    rubric = json.loads(rubric_path.read_text(encoding="utf-8"))

    vanilla = VanillaAspireBaseline()
    causal = ContractCausalAttributor()
    binder = StageBinder()

    per_episode_records: list[dict[str, Any]] = []

    for item in rubric:
        ep_id = item["episode_id"]
        run_dir = Path(item["run_dir"])

        # --- BLIND DIAGNOSIS PHASE (only sees run_dir!) ---
        loaded = load_aspire_run(run_dir)
        stages_for_vanilla, _ = binder.analyze_program(loaded.program_source)
        binder.align_calls_to_stages(stages_for_vanilla, loaded.top_calls)

        # dev_task_success is ONLY passed to Escape Refinement when all stages pass (mirroring ASPIRE Step 1)
        dev_task_ok = bool(loaded.outcome.get("task_success", False))

        rep_a: AttributionReport = vanilla.diagnose(loaded, stages_for_vanilla)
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

        # --- SCORING AGAINST GROUND TRUTH ---
        gt_fault = bool(item["gt_has_fault"])
        gt_root = str(item["gt_root_cause_phase"])
        gt_compound = set(item.get("gt_compound_phases") or [])

        def score_one(rep: AttributionReport) -> dict[str, Any]:
            detect_correct = rep.has_fault == gt_fault
            if not gt_fault:
                root_hit = not rep.has_fault
                compound_recall = 1.0 if not rep.has_fault else 0.0
                verifiable = True
            else:
                root_hit = rep.has_fault and (rep.root_cause_phase == gt_root)
                pred_set = set(rep.detected_fault_phases)
                compound_recall = (
                    len(pred_set & gt_compound) / len(gt_compound) if gt_compound else 1.0
                )
                verifiable = rep.has_fault and has_verifiable_shift_spec(rep.verifiable_fix_hypothesis)
            return {
                "detect_correct": detect_correct,
                "false_positive": (not gt_fault) and rep.has_fault,
                "false_negative": gt_fault and (not rep.has_fault),
                "root_cause_hit": root_hit,
                "compound_recall": round(compound_recall, 4),
                "verifiable_spec": verifiable,
                "report": asdict(rep),
            }

        per_episode_records.append(
            {
                "episode_id": ep_id,
                "suite": item["suite"],
                "program_ok": item["program_ok"],
                "task_success": item["task_success"],
                "steps_executed": item["steps_executed"],
                "gt_has_fault": gt_fault,
                "gt_fault_type": item["gt_fault_type"],
                "gt_symptom_phase": item["gt_symptom_phase"],
                "gt_root_cause_phase": gt_root,
                "gt_compound_phases": list(gt_compound),
                "GroupA_Vanilla": score_one(rep_a),
                "GroupB_JumpOnly": score_one(rep_b),
                "GroupC_OursFull": score_one(rep_c),
            }
        )

    summary = {}
    faulty_eps = [r for r in per_episode_records if r["gt_has_fault"]]
    healthy_eps = [r for r in per_episode_records if not r["gt_has_fault"]]

    for key in ("GroupA_Vanilla", "GroupB_JumpOnly", "GroupC_OursFull"):
        det_acc = sum(1 for r in per_episode_records if r[key]["detect_correct"]) / len(per_episode_records)
        fpr = (
            sum(1 for r in healthy_eps if r[key]["false_positive"]) / len(healthy_eps)
            if healthy_eps
            else 0.0
        )
        fnr = (
            sum(1 for r in faulty_eps if r[key]["false_negative"]) / len(faulty_eps)
            if faulty_eps
            else 0.0
        )
        root_acc_faulty = (
            sum(1 for r in faulty_eps if r[key]["root_cause_hit"]) / len(faulty_eps)
            if faulty_eps
            else 0.0
        )
        overall_acc = sum(1 for r in per_episode_records if r[key]["root_cause_hit"]) / len(per_episode_records)
        comp_rec = (
            sum(r[key]["compound_recall"] for r in faulty_eps) / len(faulty_eps)
            if faulty_eps
            else 0.0
        )
        ver_rate = (
            sum(1 for r in faulty_eps if r[key]["verifiable_spec"]) / len(faulty_eps)
            if faulty_eps
            else 0.0
        )
        escape_count = sum(
            1 for r in faulty_eps if r[key]["report"]["contract_escape_triggered"]
        )
        summary[key] = {
            "fault_detection_acc": round(det_acc, 4),
            "healthy_false_positive_rate": round(fpr, 4),
            "silent_escape_false_negative_rate": round(fnr, 4),
            "faulty_root_cause_hit_at_1": round(root_acc_faulty, 4),
            "overall_exact_verdict_acc": round(overall_acc, 4),
            "compound_fault_phase_recall": round(comp_rec, 4),
            "verifiable_hypothesis_rate": round(ver_rate, 4),
            "contract_escapes_caught": escape_count,
        }

    return {"summary": summary, "episodes": per_episode_records}


def render_markdown_report(data: dict[str, Any]) -> str:
    s = data["summary"]
    lines = [
        "# ASPIRE Step 0 离线归因对比实验报告",
        "",
        "## 1. 总体定量指标对比（8 个黄金回合：6 个真实故障模式 + 2 个健康对照）",
        "",
        "| 评测指标 | Group A: Vanilla ASPIRE (扁平日志) | Group B: Ours w/o Readiness&DAG (仅突增点) | Group C: Ours-Full (双契约+逃逸补全+因果图) |",
        "| :--- | :---: | :---: | :---: |",
        f"| **故障检出准确率 (Detection Acc)** | {s['GroupA_Vanilla']['fault_detection_acc']*100:.1f}% | {s['GroupB_JumpOnly']['fault_detection_acc']*100:.1f}% | **{s['GroupC_OursFull']['fault_detection_acc']*100:.1f}%** |",
        f"| **健康回合误报率 (False Positive ↓)** | {s['GroupA_Vanilla']['healthy_false_positive_rate']*100:.1f}% | {s['GroupB_JumpOnly']['healthy_false_positive_rate']*100:.1f}% | **{s['GroupC_OursFull']['healthy_false_positive_rate']*100:.1f}%** |",
        f"| **静默逃逸漏报率 (Silent Escape FN ↓)** | {s['GroupA_Vanilla']['silent_escape_false_negative_rate']*100:.1f}% | {s['GroupB_JumpOnly']['silent_escape_false_negative_rate']*100:.1f}% | **{s['GroupC_OursFull']['silent_escape_false_negative_rate']*100:.1f}%** |",
        f"| **故障根因定位准确率 (Root-Cause Hit@1)** | {s['GroupA_Vanilla']['faulty_root_cause_hit_at_1']*100:.1f}% | {s['GroupB_JumpOnly']['faulty_root_cause_hit_at_1']*100:.1f}% | **{s['GroupC_OursFull']['faulty_root_cause_hit_at_1']*100:.1f}%** |",
        f"| **复合故障阶段召回率 (Compound Recall)** | {s['GroupA_Vanilla']['compound_fault_phase_recall']*100:.1f}% | {s['GroupB_JumpOnly']['compound_fault_phase_recall']*100:.1f}% | **{s['GroupC_OursFull']['compound_fault_phase_recall']*100:.1f}%** |",
        f"| **可证伪修复假设覆盖率 (Verifiable Spec)** | {s['GroupA_Vanilla']['verifiable_hypothesis_rate']*100:.1f}% | {s['GroupB_JumpOnly']['verifiable_hypothesis_rate']*100:.1f}% | **{s['GroupC_OursFull']['verifiable_hypothesis_rate']*100:.1f}%** |",
        "",
        "---",
        "",
        "## 2. 逐回合归因明细对比",
        "",
        "| 回合 ID | 真实症状 → 真实根因 | Group A (Vanilla) 预测 | Group B (Jump-Only) 预测 | Group C (Ours-Full) 预测 | 契约逃逸补全 |",
        "| :--- | :--- | :--- | :--- | :--- | :---: |",
    ]

    for ep in data["episodes"]:
        gt_str = (
            "无故障 (NO_FAULT)"
            if not ep["gt_has_fault"]
            else f"`{ep['gt_symptom_phase']}` → **`{ep['gt_root_cause_phase']}`**"
        )

        def fmt_pred(entry: dict[str, Any]) -> str:
            rep = entry["report"]
            mark = "PASS" if entry["root_cause_hit"] else "FAIL"
            pred = "NO_FAULT" if not rep["has_fault"] else f"`{rep['root_cause_phase']}` ({rep['root_cause_stage_id']})"
            return f"[{mark}] {pred}"

        esc = "YES" if ep["GroupC_OursFull"]["report"]["contract_escape_triggered"] else "-"
        lines.append(
            f"| `{ep['episode_id']}` | {gt_str} | {fmt_pred(ep['GroupA_Vanilla'])} | {fmt_pred(ep['GroupB_JumpOnly'])} | {fmt_pred(ep['GroupC_OursFull'])} | {esc} |"
        )

    lines.extend(["", "---", "", "## 3. Group C (Ours-Full) 关键复杂案例的 Stage 契约表与因果链输出", ""])
    for ep in data["episodes"]:
        rep_c = ep["GroupC_OursFull"]["report"]
        lines.append(f"### `{ep['episode_id']}` ({ep['gt_fault_type']})")
        if rep_c["stage_table"]:
            lines.append("| Stage ID | 代码行区间 | 执行态 | 调用数 | Completion | Readiness | 偏离度 | AST 上游依赖 |")
            lines.append("| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |")
            for row in rep_c["stage_table"]:
                df_str = ", ".join(f"{k}:{v}" for k, v in row["dataflow_in"].items()) or "-"
                lines.append(
                    f"| `{row['stage_id']}` | {row['lines'][0]}–{row['lines'][1]} | `{row['exec']}` | {row['calls']} | `{row['completion']}` | `{row['readiness']}` | {row['deviation']:.2f} | `{df_str}` |"
                )
        lines.append(f"- **决定性证据链**：{rep_c['decisive_evidence']}")
        lines.append(f"- **可验证优化建议**：{rep_c['verifiable_fix_hypothesis']}")
        lines.append("")

    return "\n".join(lines)


def main() -> int:
    results_dir = ROOT / "results"
    results_dir.mkdir(parents=True, exist_ok=True)

    data = evaluate_all()
    json_out = results_dir / "step0_comparison.json"
    md_out = results_dir / "step0_report.md"

    json_out.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_text = render_markdown_report(data)
    md_out.write_text(md_text + "\n", encoding="utf-8")

    print("=== STEP 0 SUMMARY ===")
    for k, v in data["summary"].items():
        print(f"  {k}: {v}")
    print(f"\nReport written to: {md_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
