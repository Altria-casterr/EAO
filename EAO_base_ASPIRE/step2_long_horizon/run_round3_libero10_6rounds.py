"""Round 3 Extended 6-Round Campaign on `libero_10_swap:3` (`Ours` First -> `Native ASPIRE` Second).

Experimental Protocol Specified by User:
  - Scenario: `libero-pro / libero_10_swap / task_3`
    ("put the black bowl in the bottom drawer of the cabinet and close it")
  - Iterative Repair Budget: **6 rounds (`v01 .. v06`)** over all 15 training seeds (`51..65`).
  - Held-Out Evaluation: Full 50 test seeds (`1..50`).
  - Execution Order:
      1) Shared Stage 0 (`v00_initial.py` + `dev_v00` + `heldout50_v00`)
      2) **Our Method (`ours`) FIRST**: 6 rounds (`v01..v06`) -> `heldout50_ours` (50 test seeds)
      3) **Native ASPIRE (`vanilla`) SECOND**: 6 rounds (`v01..v06`) -> `heldout50_vanilla` (50 test seeds)
  - Stage 0 ENABLED (`不禁 stage0`), Shared Skill Library STRICTLY DISABLED (`禁用技能库`).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
from typing import Any

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step1_real_eval.core.llm_backends import create_auto_backend
from step2_long_horizon.core.long_causal_attributor import QuantitativeCausalAttributor
from step2_long_horizon.run_round2_campaign import (
    DEV_SEEDS,
    HELDOUT_SEEDS,
    SANDBOX_RULES_REMINDER,
    find_seed_run_dir,
    invoke_dsh_codegen,
    link_readonly_Stage0_into_arm,
    run_resumable_sweep,
    run_stage0_shared,
    write_status,
)

TASK_CFG = {
    "slug": "libero_10_swap_t3_bowl_bottom_drawer_close",
    "benchmark": "libero-pro",
    "suite": "libero_10_swap",
    "task_id": 3,
    "desc": "put the black bowl in the bottom drawer of the cabinet and close it",
}


def bootstrap_stage0_from_existing(src_task_dir: Path, dst_task_dir: Path) -> bool:
    """Reuse completed Stage 0 (`v00_initial.py`, `dev_v00`, `heldout50_v00`) cleanly via copy/symlink."""
    src_s0 = src_task_dir / "stage0"
    if not (src_s0 / "code" / "v00_initial.py").is_file() or not (src_s0 / "dev_v00" / "sweep_summary.json").is_file():
        return False

    dst_s0 = dst_task_dir / "stage0"
    if not (dst_s0 / "code" / "v00_initial.py").is_file():
        dst_s0.mkdir(parents=True, exist_ok=True)
        for item in ("docs", "code", "task_analysis.md"):
            s_item = src_s0 / item
            d_item = dst_s0 / item
            if s_item.is_dir() and not d_item.exists():
                shutil.copytree(s_item, d_item)
            elif s_item.is_file() and not d_item.exists():
                shutil.copyfile(s_item, d_item)
        for heavy in ("explore_snapshot", "explore_probe", "dev_v00"):
            s_h = src_s0 / heavy
            d_h = dst_s0 / heavy
            if s_h.exists() and not d_h.exists():
                os.symlink(s_h.resolve(), d_h)

    src_h50 = src_task_dir / "heldout50_v00"
    dst_h50 = dst_task_dir / "heldout50_v00"
    if (src_h50 / "sweep_summary.json").is_file() and not dst_h50.exists():
        os.symlink(src_h50.resolve(), dst_h50)
    return True


def run_arm_6round_training(
    *,
    arm: str,  # "ours" | "vanilla"
    max_rounds: int,
    task_cfg: dict[str, Any],
    task_root: Path,
    s0_dir: Path,
    v00_dev_sweep: dict[str, Any],
    aspire_root: Path,
    gpu: int,
    attributor: QuantitativeCausalAttributor,
    campaign_root: Path,
) -> dict[str, Any]:
    """Run up to ``max_rounds`` (`v01..v06`) iterative repair rounds across all 15 training seeds (`51..65`)."""
    arm_root = task_root / arm
    arm_ws = arm_root / "workspace"
    link_readonly_Stage0_into_arm(arm_ws, s0_dir, aspire_root)

    history_file = arm_root / "training_history.json"
    if history_file.is_file():
        history = json.loads(history_file.read_text(encoding="utf-8"))
    else:
        history = {"arm": arm, "max_rounds": max_rounds, "versions": []}

    if not any(v["version"] == "v00" for v in history["versions"]):
        v00_entry: dict[str, Any] = {
            "version": "v00",
            "program": str(arm_ws / "code" / "v00_initial.py"),
            "program_sha256": v00_dev_sweep["program_sha256"],
            "codegen_wall_s": 0.0,
            "audit_pass": True,
            "passes": v00_dev_sweep["passes"],
            "pass_rate": v00_dev_sweep["pass_rate"],
            "program_ok_count": v00_dev_sweep["program_ok_count"],
            "sweep_dir": str(s0_dir / "dev_v00"),
        }
        if arm == "ours":
            diag0 = attributor.summarize_15seed_sweep(
                version_name="v00",
                seed_run_dirs=v00_dev_sweep["seed_dirs"],
            )
            (arm_root / "contract_brief_v00.json").write_text(
                json.dumps(diag0, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            v00_entry["robust_selection_score"] = diag0["robust_selection_score"]
            v00_entry["mean_sat_stage_ratio"] = diag0.get("mean_sat_stage_ratio", 0.0)
            v00_entry["mean_max_deviation"] = diag0["mean_max_deviation"]
            v00_entry["fragile_passes_count"] = len(diag0["fragile_passes"])
        history["versions"].append(v00_entry)
        history_file.write_text(json.dumps(history, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    for r_idx in range(1, max_rounds + 1):
        v_tag = f"v{r_idx:02d}"
        existing_v = next((v for v in history["versions"] if v["version"] == v_tag), None)
        if existing_v is not None:
            continue

        legal_so_far = [v for v in history["versions"] if v.get("audit_pass", True)] or history["versions"]
        if arm == "vanilla":
            best_so_far = max(legal_so_far, key=lambda x: (x["passes"], x["program_ok_count"]))
            if best_so_far["passes"] >= len(DEV_SEEDS):
                print(f"  [{arm}] Reached 15/15 on dev seeds at {best_so_far['version']}; stopping early.", flush=True)
                break
        else:
            best_so_far = max(
                legal_so_far,
                key=lambda x: (x.get("robust_selection_score", x["passes"]), x["passes"]),
            )
            if best_so_far["passes"] >= len(DEV_SEEDS) and best_so_far.get("fragile_passes_count", 0) == 0:
                print(f"  [{arm}] Reached 15/15 clean contract-verified passes at {best_so_far['version']}; stopping early.", flush=True)
                break

        write_status(
            campaign_root,
            f"{task_cfg['slug']}:{arm}:{v_tag}",
            f"Generating {v_tag}/{max_rounds:02d} from best={best_so_far['version']} ({best_so_far['passes']}/15)",
        )

        best_sweep_dir = Path(best_so_far["sweep_dir"])
        best_seed_dirs = {s: find_seed_run_dir(best_sweep_dir, s) for s in DEV_SEEDS}
        best_seed_dirs = {s: p for s, p in best_seed_dirs.items() if p is not None}

        cand_prog = arm_ws / "code" / f"{v_tag}_repair.py"
        extra_brief = ""
        if arm == "ours":
            brief_file = arm_root / f"contract_brief_{best_so_far['version']}.json"
            if brief_file.is_file():
                diag_best = json.loads(brief_file.read_text(encoding="utf-8"))
            else:
                diag_best = attributor.summarize_15seed_sweep(
                    version_name=best_so_far["version"],
                    seed_run_dirs=best_seed_dirs,
                )
                brief_file.write_text(json.dumps(diag_best, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

            prev_section = ""
            latest_ver = history["versions"][-1]
            if latest_ver["version"] != best_so_far["version"]:
                prev_brief_file = arm_root / f"contract_brief_{latest_ver['version']}.json"
                if prev_brief_file.is_file():
                    diag_prev = json.loads(prev_brief_file.read_text(encoding="utf-8"))
                    prev_section = (
                        f"\n\n--- 上一轮候选 ({latest_ver['version']}: `{latest_ver['program']}`) 的契约偏差与回归反馈（请结合吸收，切勿重复同一失败机制） ---\n"
                        + diag_prev["brief_text"]
                    )

            extra_brief = (
                "\n\n=== 结构化双契约与定量因果回溯诊断简报 ===\n"
                + diag_best["brief_text"]
                + prev_section
                + "\n\n[契约驱动修复准则]：\n"
                "1. 请以本契约因果简报定位的主导失败簇、关键证据与上游 3D 几何传递提示为主线，仅对 1-2 个代表性种子的 `program-result.json`/关键帧做针对性核验即可落笔修复；切勿耗费大量时间编写数百行离线物理仿真/mock 脚本。\n"
                "2. 阻抗/OSC 控制器下 `move_to_pose` 存在 2–4 cm 近失残差（尤其大角度转腕或接触时）属正常物理现象：请直接按实测末端位姿闭环推进目标位姿，切勿把常规运动切碎成数十个 2–3 cm 微步调用以免耗尽 2000 步预算。\n"
                "======================================================\n"
            )

        if arm == "ours":
            ver_history_lines = "\n".join(
                f"  - {v['version']}: dev_passes={v['passes']}/15, subgoal_sat_ratio={v.get('mean_sat_stage_ratio', 0.0):.3f}, "
                f"fragile={v.get('fragile_passes_count', 0)}, program_ok={v['program_ok_count']}/15, "
                f"code={v['program']}, runs={arm_ws / 'runs' / v['version']}"
                for v in history["versions"]
            )
        else:
            ver_history_lines = "\n".join(
                f"  - {v['version']}: dev_passes={v['passes']}/15, program_ok={v['program_ok_count']}/15, "
                f"code={v['program']}, runs={arm_ws / 'runs' / v['version']}"
                for v in history["versions"]
            )

        repair_prompt = (
            f"你是 ASPIRE 长时程任务迭代修复开发者（实验组：{arm}，当前修复轮次：{v_tag} / 共 {max_rounds} 轮）。\n"
            f"任务：{task_cfg['benchmark']} / {task_cfg['suite']} / task_{task_cfg['task_id']} — `{task_cfg['desc']}`\n"
            f"工作空间（仅允许读写此工作空间内文件，严格禁用共享技能库 skills/*.md、禁用其他任务或外部目录）：{arm_ws}\n"
            f"公开文档：{arm_ws / 'docs/api-reference.md'}、{arm_ws / 'docs/run-artifacts.md'}\n"
            f"场景分析与变更记录：{arm_ws / 'task_analysis.md'}、{arm_ws / 'CHANGELOG.md'}\n"
            f"已执行版本在 15 个训练种子（51..65）上的得分：\n{ver_history_lines}\n"
            f"当前最佳基线程序：`{best_so_far['program']}`（{best_so_far['passes']}/15 通过）"
            f"{extra_brief}\n"
            "请按失败模式（而非单一种子特化）分析训练集中失败回合的根本原因，在不破坏已达成子目标与已通过种子的前提下编写下一版完整程序：\n"
            f"  目标输出路径：`{cand_prog}`\n"
            f"并向 `{arm_ws / 'CHANGELOG.md'}` 追加一行记录本次修复的失败模式。\n"
            f"{SANDBOX_RULES_REMINDER}\n"
            "写完文件后立即结束，不自行启动仿真进程、不创建子智能体。"
        )

        gen_s, audit_ok, audit_issues = invoke_dsh_codegen(
            prompt=repair_prompt,
            cwd=arm_ws,
            out_program=cand_prog,
            aspire_root=aspire_root,
            timeout_s=1600,
        )

        sweep_out = arm_root / f"dev_{v_tag}"
        runs_link = arm_ws / "runs" / v_tag
        if not runs_link.exists():
            runs_link.parent.mkdir(parents=True, exist_ok=True)
            os.symlink(sweep_out, runs_link)

        if audit_ok:
            sw = run_resumable_sweep(
                aspire_root=aspire_root,
                gpu=gpu,
                benchmark=task_cfg["benchmark"],
                suite=task_cfg["suite"],
                task_id=task_cfg["task_id"],
                program_path=cand_prog,
                seeds=DEV_SEEDS,
                output_root=sweep_out,
                max_steps=2000,
                workers=4,
            )
        else:
            raw_bytes = cand_prog.read_bytes() if cand_prog.is_file() else b""
            sw = {
                "program_sha256": hashlib.sha256(raw_bytes).hexdigest(),
                "passes": 0,
                "pass_rate": 0.0,
                "program_ok_count": 0,
                "seed_dirs": {},
            }

        v_entry: dict[str, Any] = {
            "version": v_tag,
            "program": str(cand_prog),
            "program_sha256": sw["program_sha256"],
            "codegen_wall_s": gen_s,
            "audit_pass": audit_ok,
            "audit_issues": audit_issues,
            "passes": sw["passes"],
            "pass_rate": sw["pass_rate"],
            "program_ok_count": sw["program_ok_count"],
            "sweep_dir": str(sweep_out),
        }
        if arm == "ours" and audit_ok and sw["seed_dirs"]:
            prev_passed = [
                int(k)
                for k, row in json.loads((best_sweep_dir / "sweep_summary.json").read_text(encoding="utf-8"))["results"].items()
                if row["task_success"]
            ]
            diag_v = attributor.summarize_15seed_sweep(
                version_name=v_tag,
                seed_run_dirs=sw["seed_dirs"],
                prev_passing_seeds=prev_passed,
            )
            (arm_root / f"contract_brief_{v_tag}.json").write_text(
                json.dumps(diag_v, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            v_entry["robust_selection_score"] = diag_v["robust_selection_score"]
            v_entry["mean_sat_stage_ratio"] = diag_v.get("mean_sat_stage_ratio", 0.0)
            v_entry["mean_max_deviation"] = diag_v["mean_max_deviation"]
            v_entry["fragile_passes_count"] = len(diag_v["fragile_passes"])

        history["versions"].append(v_entry)
        history_file.write_text(json.dumps(history, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    legal_versions = [v for v in history["versions"] if v.get("audit_pass", True)]
    if arm == "vanilla":
        selected = max(legal_versions, key=lambda x: (x["passes"], x["program_ok_count"]))
    else:
        selected = max(
            legal_versions,
            key=lambda x: (x.get("robust_selection_score", x["passes"]), x["passes"]),
        )

    fix_code = arm_root / "fix_code.py"
    shutil.copyfile(selected["program"], fix_code)
    history["selected_version"] = selected["version"]
    history["selected_sha256"] = selected["program_sha256"]
    history["selected_dev_passes"] = selected["passes"]
    history["total_repair_codegen_s"] = round(sum(v.get("codegen_wall_s", 0.0) for v in history["versions"]), 1)
    history_file.write_text(json.dumps(history, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return history


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--campaign-root",
        default="/data/models/eao_contract_eval/round3_campaigns/libero10_t3_6rounds",
    )
    parser.add_argument(
        "--seed-stage0-from",
        default="/data/models/eao_contract_eval/round2_campaigns/full_15dev_50test/libero_10_swap_t3_bowl_bottom_drawer_close",
    )
    parser.add_argument("--aspire-root", default="/home/amax/ws/EAO/ASPIRE")
    parser.add_argument("--gpu", type=int, default=3)
    parser.add_argument("--max-rounds", type=int, default=6)
    parser.add_argument("--backend", default="dsh")
    args = parser.parse_args()

    campaign_root = Path(args.campaign_root)
    campaign_root.mkdir(parents=True, exist_ok=True)
    aspire_root = Path(args.aspire_root)

    backend = create_auto_backend(preferred=args.backend, cache_dir=campaign_root / "llm_cache")
    attributor = QuantitativeCausalAttributor(backend=backend)

    slug = TASK_CFG["slug"]
    t_root = campaign_root / slug
    t_root.mkdir(parents=True, exist_ok=True)

    # 0. Shared Stage 0 (reuse verified Stage 0 if available, otherwise run Stage 0 from scratch)
    if args.seed_stage0_from and Path(args.seed_stage0_from).is_dir():
        boot_ok = bootstrap_stage0_from_existing(Path(args.seed_stage0_from), t_root)
        if boot_ok:
            print(f"  [Stage 0] Linked shared Stage 0 baseline from {args.seed_stage0_from}", flush=True)

    write_status(campaign_root, f"{slug}:stage0", "Verifying shared Stage 0 v00 15-seed dev & 50-seed test sweeps")
    v00_prog, v00_dev = run_stage0_shared(
        task_cfg=TASK_CFG,
        task_root=t_root,
        aspire_root=aspire_root,
        gpu=args.gpu,
    )
    v00_test = run_resumable_sweep(
        aspire_root=aspire_root,
        gpu=args.gpu,
        benchmark=TASK_CFG["benchmark"],
        suite=TASK_CFG["suite"],
        task_id=TASK_CFG["task_id"],
        program_path=v00_prog,
        seeds=HELDOUT_SEEDS,
        output_root=t_root / "heldout50_v00",
        max_steps=2000,
        workers=4,
    )

    overall_summary: dict[str, Any] = {
        "campaign_root": str(campaign_root),
        "protocol": {
            "task": f"{TASK_CFG['benchmark']}/{TASK_CFG['suite']}/task_{TASK_CFG['task_id']}",
            "instruction": TASK_CFG["desc"],
            "dev_seeds": "51..65 (15 seeds)",
            "heldout_test_seeds": "1..50 (50 seeds)",
            "execution_order": ["ours", "vanilla"],
            "stage0_enabled": True,
            "shared_skill_library_enabled": False,
            "max_repair_rounds": args.max_rounds,
            "max_steps": 2000,
        },
        "v00_initial": {
            "dev_15": f"{v00_dev['passes']}/15 ({v00_dev['pass_rate']*100:.1f}%)",
            "test_50": f"{v00_test['passes']}/50 ({v00_test['pass_rate']*100:.1f}%)",
            "dev_passes": v00_dev["passes"],
            "test_passes": v00_test["passes"],
        },
    }

    # 1. PHASE 1: OUR METHOD (`ours`) FIRST — 6-Round Iterative Repair + 50-Seed Held-Out Test!
    ours_hist = run_arm_6round_training(
        arm="ours",
        max_rounds=args.max_rounds,
        task_cfg=TASK_CFG,
        task_root=t_root,
        s0_dir=t_root / "stage0",
        v00_dev_sweep=v00_dev,
        aspire_root=aspire_root,
        gpu=args.gpu,
        attributor=attributor,
        campaign_root=campaign_root,
    )

    ours_fix = t_root / "ours" / "fix_code.py"
    if ours_hist["selected_sha256"] == v00_dev["program_sha256"]:
        ours_test = v00_test
    else:
        write_status(campaign_root, f"{slug}:heldout50_ours", "Running 50-seed test sweep for ours/fix_code.py")
        ours_test = run_resumable_sweep(
            aspire_root=aspire_root,
            gpu=args.gpu,
            benchmark=TASK_CFG["benchmark"],
            suite=TASK_CFG["suite"],
            task_id=TASK_CFG["task_id"],
            program_path=ours_fix,
            seeds=HELDOUT_SEEDS,
            output_root=t_root / "heldout50_ours",
            max_steps=2000,
            workers=4,
        )

    overall_summary["ours"] = {
        "selected_version": ours_hist["selected_version"],
        "repair_codegen_s": ours_hist["total_repair_codegen_s"],
        "dev_progression": [f"{v['version']}:{v['passes']}/15" for v in ours_hist["versions"]],
        "dev_15": f"{ours_hist['selected_dev_passes']}/15 ({ours_hist['selected_dev_passes']/15*100:.1f}%)",
        "test_50": f"{ours_test['passes']}/50 ({ours_test['pass_rate']*100:.1f}%)",
        "dev_passes": ours_hist["selected_dev_passes"],
        "test_passes": ours_test["passes"],
    }
    (campaign_root / "round3_summary.json").write_text(
        json.dumps(overall_summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    write_status(
        campaign_root,
        f"{slug}:ours_complete",
        f"Ours finished: dev={overall_summary['ours']['dev_15']}, test={overall_summary['ours']['test_50']}. Starting Vanilla ASPIRE!",
    )

    # 2. PHASE 2: NATIVE ASPIRE (`vanilla`) SECOND — 6-Round Iterative Repair + 50-Seed Held-Out Test!
    van_hist = run_arm_6round_training(
        arm="vanilla",
        max_rounds=args.max_rounds,
        task_cfg=TASK_CFG,
        task_root=t_root,
        s0_dir=t_root / "stage0",
        v00_dev_sweep=v00_dev,
        aspire_root=aspire_root,
        gpu=args.gpu,
        attributor=attributor,
        campaign_root=campaign_root,
    )

    van_fix = t_root / "vanilla" / "fix_code.py"
    if van_hist["selected_sha256"] == v00_dev["program_sha256"]:
        van_test = v00_test
    elif van_hist["selected_sha256"] == ours_hist["selected_sha256"]:
        van_test = ours_test
    else:
        write_status(campaign_root, f"{slug}:heldout50_vanilla", "Running 50-seed test sweep for vanilla/fix_code.py")
        van_test = run_resumable_sweep(
            aspire_root=aspire_root,
            gpu=args.gpu,
            benchmark=TASK_CFG["benchmark"],
            suite=TASK_CFG["suite"],
            task_id=TASK_CFG["task_id"],
            program_path=van_fix,
            seeds=HELDOUT_SEEDS,
            output_root=t_root / "heldout50_vanilla",
            max_steps=2000,
            workers=4,
        )

    overall_summary["vanilla"] = {
        "selected_version": van_hist["selected_version"],
        "repair_codegen_s": van_hist["total_repair_codegen_s"],
        "dev_progression": [f"{v['version']}:{v['passes']}/15" for v in van_hist["versions"]],
        "dev_15": f"{van_hist['selected_dev_passes']}/15 ({van_hist['selected_dev_passes']/15*100:.1f}%)",
        "test_50": f"{van_test['passes']}/50 ({van_test['pass_rate']*100:.1f}%)",
        "dev_passes": van_hist["selected_dev_passes"],
        "test_passes": van_test["passes"],
    }
    (campaign_root / "round3_summary.json").write_text(
        json.dumps(overall_summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    write_status(
        campaign_root,
        "complete",
        "All 6-round Ours + Vanilla training and 50-seed test evaluations finished!",
        overall_summary,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
