"""Step 1B Online Closed-Loop Contract-Guided Skill Repair A/B Harness (`172.130.0.5`).

Runs a strictly controlled repair comparison starting from an identical faulty version
(default: ``dsh-drawer v01_handle_gate.py`` where dev success is 1/3 — seed 52 passes,
seed 51 slips during pull_2, seed 53 pinches empty air; or any custom LIBERO-Pro task):
  - Arm 1 (``vanilla``): Standard ASPIRE repair prompt (`subagent-prompt.md` style).
  - Arm 2 (``ours``):    Injects our Multi-Seed Dual-Contract & Causal Attribution Brief
                         (explicit anchor-seed non-regression invariants + root-cause stage
                         line spans + falsifiable Expected Observable Shift gates).

Both arms use the exact same ``dsh --profile headless`` developer model, undergo static
``_ProgramValidator`` + non-privileged AST audit, and execute serially on LIBERO seeds
51/52/53 (dev) and 66/67 (unseen) via ``cap-harness run``.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Any

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.loader import load_aspire_run
from step1_real_eval.core.causal_attributor_v1 import ZeroShotCausalAttributor
from step1_real_eval.core.llm_backends import create_auto_backend


FORBIDDEN_TOKENS = (
    "sim.",
    "native_env",
    "_check_success",
    "inner.",
    ".bddl",
    ".xml",
    ".urdf",
)


def audit_generated_program(code_text: str, aspire_root: Path) -> tuple[bool, list[str]]:
    """Verify syntax, zero imports, zero underscore attributes, and cap_harness _ProgramValidator."""
    issues: list[str] = []
    try:
        tree = ast.parse(code_text)
    except SyntaxError as exc:
        return False, [f"SyntaxError: {exc}"]

    for sub in ast.walk(tree):
        if isinstance(sub, (ast.Import, ast.ImportFrom)):
            issues.append(f"Forbidden import at line {getattr(sub, 'lineno', '?')}")
        elif isinstance(sub, ast.Name) and sub.id.startswith("_"):
            issues.append(f"Forbidden underscore identifier '{sub.id}' at line {sub.lineno}")
        elif isinstance(sub, ast.Attribute) and sub.attr.startswith("_"):
            issues.append(f"Forbidden underscore attribute '.{sub.attr}' at line {sub.lineno}")

    for tok in FORBIDDEN_TOKENS:
        if tok in code_text:
            issues.append(f"Forbidden privileged token '{tok}' detected")

    # Run cap_harness._ProgramValidator if importable
    src_dir = aspire_root / "src"
    if src_dir.is_dir() and str(src_dir) not in sys.path:
        sys.path.insert(0, str(src_dir))
    try:
        from cap_harness.runtime import _ProgramValidator  # type: ignore
        _ProgramValidator().visit(tree)
    except Exception as exc:
        issues.append(f"_ProgramValidator error: {exc}")

    return len(issues) == 0, issues


def build_multiseed_contract_brief(
    run_dirs_by_seed: dict[int, Path],
    backend_mode: str = "auto",
) -> dict[str, Any]:
    """Run Group C Zero-Shot Causal Attribution across dev seeds and synthesize repair brief."""
    backend = create_auto_backend(preferred=backend_mode, cache_dir=ROOT / "cache" / "llm_cache")
    attributor = ZeroShotCausalAttributor(backend=backend)

    passing_seeds: list[int] = []
    failing_diagnostics: list[dict[str, Any]] = []

    for seed, rdir in sorted(run_dirs_by_seed.items()):
        loaded = load_aspire_run(rdir)
        task_ok = bool(loaded.outcome.get("task_success", False))
        rep = attributor.diagnose(
            loaded,
            enable_readiness_and_dag=True,
            enable_escape_refinement=True,
            dev_task_success=task_ok,
        )
        if task_ok and not rep.has_fault:
            passing_seeds.append(seed)
        else:
            failing_diagnostics.append(
                {
                    "seed": seed,
                    "task_success": task_ok,
                    "symptom_phase": rep.symptom_phase,
                    "root_cause_stage_id": rep.root_cause_stage_id,
                    "root_cause_phase": rep.root_cause_phase,
                    "root_cause_lines": list(rep.root_cause_lines),
                    "decisive_evidence": rep.decisive_evidence,
                    "verifiable_fix_hypothesis": rep.verifiable_fix_hypothesis,
                    "stage_table": rep.stage_table,
                }
            )

    lines = [
        "=== AUTOMATED MULTI-SEED DUAL-CONTRACT & CAUSAL ATTRIBUTION BRIEF ===",
        f"Non-Regression Anchor Seeds (MUST KEEP PASSING): {passing_seeds if passing_seeds else 'None yet'}",
        f"Failing Development Seeds Requiring Unified Root-Cause Fix: {[d['seed'] for d in failing_diagnostics]}",
        "",
    ]
    for diag in failing_diagnostics:
        ln0, ln1 = diag["root_cause_lines"]
        lines.extend(
            [
                f"[Seed {diag['seed']}] Root Cause: {diag['root_cause_stage_id']} ({diag['root_cause_phase']}, lines {ln0}-{ln1}) "
                f"-> Downstream Symptom: {diag['symptom_phase']}",
                f"  - Evidence: {diag['decisive_evidence']}",
                f"  - Verifiable Fix Requirement: {diag['verifiable_fix_hypothesis']}",
                "",
            ]
        )
    lines.extend(
        [
            "REPAIR CONSTRAINTS:",
            "1. Patch ONLY the identified root-cause stage(s) and downstream recovery logic; DO NOT alter upstream perception/selection stages whose Completion & Readiness contracts are already SAT across all seeds!",
            "2. Zero `import` statements (use `** 0.5` instead of `math.sqrt`), zero `_`-prefixed names, public ASPIRE APIs only.",
            "3. Expose measured stage check values in `result` so the post-repair contract verifier can confirm the Expected Observable Shift.",
        ]
    )
    return {
        "passing_seeds": passing_seeds,
        "failing_diagnostics": failing_diagnostics,
        "brief_text": "\n".join(lines),
    }


def stage_clean_v01_workspace(
    *,
    base_program: Path,
    run_dirs_by_seed: dict[int, Path],
    aspire_root: Path,
    stage_dir: Path,
) -> tuple[Path, dict[int, Path], Path]:
    """Create a leak-proof directory containing ONLY v01 code, public API docs, and v01 seed artifacts."""
    if stage_dir.exists():
        shutil.rmtree(stage_dir)
    stage_dir.mkdir(parents=True, exist_ok=True)
    staged_prog = stage_dir / "v01_base.py"
    shutil.copyfile(base_program, staged_prog)

    api_doc_src = aspire_root / "docs" / "api-reference.md"
    staged_api_doc = stage_dir / "api-reference.md"
    if api_doc_src.is_file():
        shutil.copyfile(api_doc_src, staged_api_doc)

    staged_seeds: dict[int, Path] = {}
    for seed, orig_rdir in sorted(run_dirs_by_seed.items()):
        sdir = stage_dir / "seeds" / f"seed_{seed}"
        sdir.mkdir(parents=True, exist_ok=True)
        for item_name in ("run.json", "outcome.json", "source", "trace", "episode", "media"):
            target = orig_rdir / item_name
            if target.exists():
                os.symlink(target, sdir / item_name)
        staged_seeds[seed] = sdir
    return staged_prog, staged_seeds, staged_api_doc


def generate_candidate_repair(
    *,
    arm: str,
    base_program: Path,
    run_dirs_by_seed: dict[int, Path],
    api_doc_path: Path,
    contract_brief_text: str,
    out_program: Path,
    aspire_root: Path,
    dsh_bin: str = "/home/amax/.npm-global/bin/dsh",
) -> tuple[Path, bool, list[str]]:
    """Invoke `dsh --profile headless` in an isolated workspace to write ``v02_<arm>_repair.py``."""
    out_program.parent.mkdir(parents=True, exist_ok=True)
    seed_listing = "\n".join(f"  - seed {s}: {p}" for s, p in sorted(run_dirs_by_seed.items()))
    extra_section = f"\n\n{contract_brief_text}\n" if arm == "ours" else ""

    prompt = (
        f"你是 ASPIRE 机器人策略修复开发者（实验分组：{arm}）。\n"
        f"公开 API 参考文档：{api_doc_path}\n"
        f"待修复基线程序（当前开发集成功率 1/3，seed 52 成功，seed 51 与 53 失败）：{base_program}\n"
        f"开发种子公开产物目录（仅允许读取上述文件与下列三个种子目录内的公开轨迹/结果/关键帧，严禁访问任何外部路径）：\n"
        f"{seed_listing}"
        f"{extra_section}\n"
        f"请诊断共同失败根因，完成单轮统一修复，并将完整可运行的 Python 程序写入：{out_program}\n"
        "硬性沙箱语法与审计约束（违反任一条将无法运行）：\n"
        "1. 严禁任何 import / from ... import 语句（开平方请用 `** 0.5`）。\n"
        "2. 严禁任何以 `_` 开头的变量名、函数名或属性访问——注意连 `for _ in range(...)` 或 `a, _ = ...` 也会被 `_ProgramValidator` 拒绝，必须使用具名变量如 `retry_idx` / `unused_val`！\n"
        "3. 严禁 `class`、`with`、`global`、`nonlocal`、`del`、`getattr`/`isinstance`。\n"
        "4. 严禁硬编码世界坐标、像素位置或按 seed 分支，仅调用 cap_harness 公开 API。\n"
        "写完目标文件后立即结束并简要汇报根因与预期可观测变化，不运行仿真、不创建子智能体。"
    )
    subprocess.run(
        [dsh_bin, "--profile", "headless", prompt],
        cwd=str(out_program.parent),
        check=True,
        timeout=900,
    )
    if not out_program.is_file():
        raise FileNotFoundError(f"DSH repair arm '{arm}' did not write {out_program}")

    audit_ok, audit_issues = audit_generated_program(out_program.read_text(encoding="utf-8"), aspire_root)
    if not audit_ok:
        fix_syntax_prompt = (
            f"你刚才生成的 `{out_program}` 未通过静态 `_ProgramValidator` 审计，错误如下：\n"
            + "\n".join(f"  - {iss}" for iss in audit_issues)
            + f"\n请仅修正上述静态语法/命名违规并覆盖写回 `{out_program}`，保持算法逻辑不变，完成后立即退出。"
        )
        subprocess.run(
            [dsh_bin, "--profile", "headless", fix_syntax_prompt],
            cwd=str(out_program.parent),
            check=True,
            timeout=300,
        )
        audit_ok, audit_issues = audit_generated_program(out_program.read_text(encoding="utf-8"), aspire_root)

    return out_program, audit_ok, audit_issues


def run_cap_harness_seeds(
    *,
    aspire_root: Path,
    benchmark: str,
    suite: str,
    task_id: int,
    program_path: Path,
    seeds: list[int],
    output_root: Path,
) -> list[dict[str, Any]]:
    """Execute repaired program serially across ``seeds`` using verified EGL environment on GPU 3."""
    cap_bin = aspire_root / ".venv-libero" / "bin" / "cap-harness"
    env = os.environ.copy()
    env.setdefault("MUJOCO_GL", "egl")
    env.setdefault("PYOPENGL_PLATFORM", "egl")
    env.setdefault("EGL_PLATFORM", "device")
    env.setdefault("CUDA_VISIBLE_DEVICES", "3")
    env.setdefault("MUJOCO_EGL_DEVICE_ID", "3")
    trials: list[dict[str, Any]] = []
    for seed in seeds:
        seed_out = output_root / f"{seed:04d}"
        seed_out.mkdir(parents=True, exist_ok=True)
        cmd = [
            str(cap_bin),
            "run",
            "--benchmark",
            benchmark,
            "--suite",
            suite,
            "--task-id",
            str(task_id),
            "--seed",
            str(seed),
            "--program",
            str(program_path),
            "--output-root",
            str(seed_out),
            "--flat-run-dir",
            "--init-mode",
            "seeded",
            "--max-steps",
            "2000",
            "--camera-width",
            "800",
            "--camera-height",
            "512",
            "--no-videos",
        ]
        timed_out = False
        try:
            proc = subprocess.run(cmd, cwd=str(aspire_root), env=env, capture_output=True, text=True, timeout=600)
            rc = proc.returncode
        except subprocess.TimeoutExpired:
            timed_out = True
            rc = -9
        run_dirs = sorted(p for p in seed_out.glob("**/run-*") if p.is_dir())
        rdir = run_dirs[-1] if run_dirs else seed_out
        outcome_file = rdir / "outcome.json"
        outcome = json.loads(outcome_file.read_text(encoding="utf-8")) if outcome_file.is_file() else {}
        row = {
            "seed": seed,
            "exit_code": rc,
            "timed_out": timed_out,
            "run_dir": str(rdir),
            "program_ok": bool(outcome.get("program_ok", False)),
            "task_success": bool(outcome.get("task_success", False)),
            "steps_executed": int(outcome.get("steps_executed", 0)),
            "termination_reason": str(outcome.get("termination_reason", "timeout" if timed_out else "unknown")),
        }
        print(
            f"  [Sim] seed={seed} program_ok={row['program_ok']} task_success={row['task_success']} "
            f"steps={row['steps_executed']} reason={row['termination_reason']}",
            flush=True,
        )
        trials.append(row)
    return trials


def main() -> int:
    parser = argparse.ArgumentParser(description="Step 1B Online Contract-Guided Repair A/B Runner")
    parser.add_argument("--mode", choices=["dry_brief", "live_ab"], default="dry_brief")
    parser.add_argument("--backend", default="auto")
    parser.add_argument(
        "--aspire-root",
        default="/home/amax/ws/EAO/ASPIRE" if Path("/home/amax/ws/EAO/ASPIRE").is_dir() else str(WORKSPACE / "ASPIRE"),
    )
    args = parser.parse_args()

    if args.mode == "dry_brief":
        # Verify multi-seed brief synthesis locally on all 3 drawer v01 golden dev seeds (51, 52, 53)
        rubric_file = WORKSPACE / "step0_attribution" / "data" / "ground_truth_rubric.json"
        by_id = {r["episode_id"]: Path(r["run_dir"]) for r in json.loads(rubric_file.read_text(encoding="utf-8"))}
        v01_golden = {
            51: by_id["ep04_drawer_v01_seed51"],
            52: by_id["ep05_drawer_v01_seed52_ok"],
            53: by_id["ep03_drawer_v01_seed53"],
        }
        brief = build_multiseed_contract_brief(v01_golden, backend_mode=args.backend)
        out_path = ROOT / "results" / "sample_repair_brief.md"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text("```text\n" + brief["brief_text"] + "\n```\n", encoding="utf-8")
        print(brief["brief_text"])
        print(f"[Step 1B Dry-Run] Saved multi-seed repair brief -> {out_path}")
        return 0

    # Live A/B execution on 172.130.0.5 starting from dsh-drawer v01_handle_gate.py (1/3 dev)
    aspire_root = Path(args.aspire_root)
    drawer_task = (
        aspire_root
        / "outputs/runs/2026-11-11_17-30-56_dsh-drawer-functional/libero-pro/libero_goal_swap/task_0"
    )
    base_prog = drawer_task / "code" / "v01_handle_gate.py"
    v01_runs = {
        51: drawer_task / "debug/attempts/v01/0051/run-20261111T100311.949633Z-15e3a3f0",
        52: drawer_task / "debug/attempts/v01/0052/run-20261111T100537.857159Z-f517db9b",
        53: drawer_task / "debug/attempts/v01/0053/run-20261111T100732.924274Z-622a43e6",
    }
    brief = build_multiseed_contract_brief(v01_runs, backend_mode="dsh")
    ab_root = ROOT / "results" / "online_ab_drawer_v01"
    ab_root.mkdir(parents=True, exist_ok=True)
    (ab_root / "contract_brief.json").write_text(json.dumps(brief, ensure_ascii=False, indent=2), encoding="utf-8")

    staged_prog, staged_seeds, staged_api_doc = stage_clean_v01_workspace(
        base_program=base_prog,
        run_dirs_by_seed=v01_runs,
        aspire_root=aspire_root,
        stage_dir=ab_root / "clean_v01_inputs",
    )

    ab_summary: dict[str, Any] = {
        "base_program": str(base_prog),
        "base_dev_success": 1,
        "arms": {},
    }
    post_backend = create_auto_backend(preferred="dsh", cache_dir=ROOT / "cache" / "llm_cache")
    post_attributor = ZeroShotCausalAttributor(backend=post_backend)

    for arm in ("vanilla", "ours"):
        print(f"\n[Step 1B] === Generating candidate repair for arm='{arm}' ===", flush=True)
        cand_prog = ab_root / arm / f"v02_{arm}_repair.py"
        _, audit_ok, audit_issues = generate_candidate_repair(
            arm=arm,
            base_program=staged_prog,
            run_dirs_by_seed=staged_seeds,
            api_doc_path=staged_api_doc,
            contract_brief_text=brief["brief_text"],
            out_program=cand_prog,
            aspire_root=aspire_root,
        )
        print(f"[Step 1B] Arm '{arm}' static audit pass={audit_ok} issues={audit_issues}", flush=True)
        dev_trials = (
            run_cap_harness_seeds(
                aspire_root=aspire_root,
                benchmark="libero-pro",
                suite="libero_goal_swap",
                task_id=0,
                program_path=cand_prog,
                seeds=[51, 52, 53],
                output_root=ab_root / arm / "dev",
            )
            if audit_ok
            else []
        )
        unseen_trials = (
            run_cap_harness_seeds(
                aspire_root=aspire_root,
                benchmark="libero-pro",
                suite="libero_goal_swap",
                task_id=0,
                program_path=cand_prog,
                seeds=[66, 67],
                output_root=ab_root / arm / "unseen",
            )
            if audit_ok
            else []
        )
        # Verify post-repair Stage contract observable shifts across dev trials
        post_contract_verdicts: dict[str, Any] = {}
        for tr in dev_trials:
            rdir = Path(tr["run_dir"])
            if (rdir / "outcome.json").is_file():
                ld = load_aspire_run(rdir)
                rep = post_attributor.diagnose(
                    ld,
                    enable_readiness_and_dag=True,
                    enable_escape_refinement=True,
                    dev_task_success=bool(tr["task_success"]),
                )
                post_contract_verdicts[str(tr["seed"])] = {
                    "has_fault": rep.has_fault,
                    "root_cause_phase": rep.root_cause_phase,
                    "stage_table": rep.stage_table,
                }

        ab_summary["arms"][arm] = {
            "program_path": str(cand_prog),
            "program_lines": len(cand_prog.read_text(encoding="utf-8").splitlines()),
            "program_sha256": hashlib.sha256(cand_prog.read_bytes()).hexdigest(),
            "non_privileged_audit_pass": audit_ok,
            "audit_issues": audit_issues,
            "dev_program_ok": sum(1 for t in dev_trials if t["program_ok"]),
            "dev_success": sum(1 for t in dev_trials if t["task_success"]),
            "anchor_seed52_non_regression": any(t["seed"] == 52 and t["task_success"] for t in dev_trials),
            "dev_trials": dev_trials,
            "unseen_program_ok": sum(1 for t in unseen_trials if t["program_ok"]),
            "unseen_success": sum(1 for t in unseen_trials if t["task_success"]),
            "unseen_trials": unseen_trials,
            "post_repair_contracts": post_contract_verdicts,
        }
        print(
            f"[Step 1B] Arm '{arm}' complete: dev={ab_summary['arms'][arm]['dev_success']}/3, "
            f"unseen={ab_summary['arms'][arm]['unseen_success']}/2",
            flush=True,
        )

    (ab_root / "ab_comparison_summary.json").write_text(
        json.dumps(ab_summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(ab_summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
