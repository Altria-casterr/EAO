"""Full-Scale Resumable Round 2 Campaign Runner (`15 Dev Seeds + 50 Held-Out Test Seeds`).

Executes Native ASPIRE (`vanilla`) vs Our Calibrated Dual-Contract Causal Method (`ours`) on:
  1. ``libero-pro / libero_goal_swap / task_3`` ("Open the top layer of the drawer and put the bowl inside")
  2. ``libero-pro / libero_10_swap / task_3``   ("put the black bowl in the bottom drawer of the cabinet and close it")

Strict Protocol Controls:
  - Stage 0 ENABLED (`不禁 stage0`): `scene_snapshot.py` (seed 51) -> `probe_prompts.py` (seed 51) ->
    `task_analysis.md` + `v00_initial.py` -> 15-seed dev sweep (`51..65`).
  - Shared Skill Library STRICTLY DISABLED (`只禁技能库`): Isolated workspaces contain ONLY
    `api-reference.md` and `run-artifacts.md`; zero access to `.claude/skills/iterative-debugging/skills/*.md`
    and zero cross-task skill promotion.
  - Identical 15-seed training partition (`51..65`), identical 3-round repair budget (`v01..v03`),
    and full 50-seed held-out test partition (`1..50`) via `cap-harness run-batch --workers 4`.
  - 100% resumable down to individual seeds on disk.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step1_real_eval.core.llm_backends import create_auto_backend
from step1_real_eval.online_repair_harness import audit_generated_program
from step2_long_horizon.core.long_causal_attributor import QuantitativeCausalAttributor

DEV_SEEDS = list(range(51, 66))       # 15 training seeds: 51..65
HELDOUT_SEEDS = list(range(1, 51))    # 50 test seeds: 1..50
MAX_REPAIR_ROUNDS = 3                 # Up to v01, v02, v03 per arm

ROUND2_TASKS = [
    {
        "slug": "goal_swap_t3_top_drawer_bowl",
        "benchmark": "libero-pro",
        "suite": "libero_goal_swap",
        "task_id": 3,
        "desc": "Open the top layer of the drawer and put the bowl inside",
    },
    {
        "slug": "libero_10_swap_t3_bowl_bottom_drawer_close",
        "benchmark": "libero-pro",
        "suite": "libero_10_swap",
        "task_id": 3,
        "desc": "put the black bowl in the bottom drawer of the cabinet and close it",
    },
]

SANDBOX_RULES_REMINDER = """硬性沙箱语法与非特权审计红线（违反任一条将直接拒绝执行）：
1. 严禁任何 `import` / `from ... import` 语句（开平方用 `** 0.5`，禁用 `math`/`numpy`）。
2. 严禁任何以 `_` 开头的变量名、函数名或属性访问——连 `for _ in range(5)` 或 `x, _ = ...` 也会被 `_ProgramValidator` 拒绝，必须用具名变量如 `tick_idx`！
3. `RuntimeError`、`getattr`、`setattr`、`hasattr`、`isinstance`、`type` 在沙箱内置白名单中**不存在**（抛出异常请用 `Exception` 或 `ValueError`；可选字段请用 `try ... except Exception:`）。
4. 严禁 `class`、`with`、`global`、`nonlocal`、`del`。
5. 严禁读取共享技能库（本次实验禁用技能库）、其他任务代码、`examples/`、模拟器私有状态（`sim.*`/`inner.*`/`.bddl`）或硬编码世界坐标/像素/seed 分支；所有目标位姿与几何必须运行时由 `segment_text` / `mask_to_point_cloud` / `get_robot_state` 推导，并在顶层设置 `result = report`。"""


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_status(campaign_root: Path, phase: str, detail: str, extra: dict[str, Any] | None = None) -> None:
    payload = {
        "updated_at": utc_now(),
        "phase": phase,
        "detail": detail,
        **(extra or {}),
    }
    p = campaign_root / "live_status.json"
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(p)
    print(f"\n[{payload['updated_at']}] STATUS -> {phase}: {detail}", flush=True)


def find_seed_run_dir(sweep_root: Path, seed: int) -> Path | None:
    seed_folder = sweep_root / f"{seed:04d}"
    if not seed_folder.is_dir():
        return None
    outs = sorted(seed_folder.glob("**/outcome.json"), key=lambda p: p.stat().st_mtime)
    return outs[-1].parent if outs else None


def run_resumable_sweep(
    *,
    aspire_root: Path,
    gpu: int,
    benchmark: str,
    suite: str,
    task_id: int,
    program_path: Path,
    seeds: list[int],
    output_root: Path,
    max_steps: int = 2000,
    workers: int = 4,
) -> dict[str, Any]:
    """Execute ``program_path`` across ``seeds`` via ``cap-harness run-batch``, resuming finished seeds."""
    output_root.mkdir(parents=True, exist_ok=True)
    pending = [s for s in seeds if find_seed_run_dir(output_root, s) is None]

    if pending:
        cap_bin = aspire_root / ".venv-libero" / "bin" / "cap-harness"
        env = os.environ.copy()
        env.update(
            {
                "LIBERO_CONFIG_PATH": str(aspire_root / ".libero"),
                "MUJOCO_GL": "egl",
                "PYOPENGL_PLATFORM": "egl",
                "EGL_PLATFORM": "device",
                "CUDA_VISIBLE_DEVICES": str(gpu),
                "MUJOCO_EGL_DEVICE_ID": str(gpu),
                "TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD": "1",
                "CAP_HARNESS_SAM3_URL": os.environ.get("CAP_HARNESS_SAM3_URL", "http://127.0.0.1:18114"),
                "CAP_HARNESS_PYROKI_URL": os.environ.get("CAP_HARNESS_PYROKI_URL", "http://127.0.0.1:18116"),
            }
        )
        # Run in chunks of at most 25 seeds to bound wall-clock per batch invocation cleanly
        chunk_size = 25
        for c_start in range(0, len(pending), chunk_size):
            chunk = pending[c_start : c_start + chunk_size]
            log_dir = output_root / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            cmd = [
                str(cap_bin),
                "run-batch",
                "--benchmark",
                benchmark,
                "--suite",
                suite,
                "--task-id",
                str(task_id),
                "--seeds",
                *[str(s) for s in chunk],
                "--program",
                str(program_path),
                "--output-root",
                str(output_root),
                "--flat-run-dir",
                "--no-videos",
                "--init-mode",
                "seeded",
                "--max-steps",
                str(max_steps),
                "--camera-width",
                "800",
                "--camera-height",
                "512",
                "--workers",
                str(min(workers, len(chunk))),
                "--recycle-after",
                "8",
                "--log-dir",
                str(log_dir),
                "--results-jsonl",
                str(output_root / "results.jsonl"),
                "--summary",
                str(output_root / "batch.json"),
            ]
            t0 = time.time()
            print(
                f"  [Batch Sim] {program_path.name} -> {len(chunk)} seeds ({chunk[0]}..{chunk[-1]}) on GPU {gpu} ...",
                flush=True,
            )
            try:
                subprocess.run(cmd, cwd=str(aspire_root), env=env, check=False, timeout=1500)
            except subprocess.TimeoutExpired:
                print("  [WARN] run-batch hit 1500s timeout; cleaning up worker children...", flush=True)
                subprocess.run(["pkill", "-f", str(program_path)], check=False)
            print(f"  [Batch Sim] Chunk finished in {time.time() - t0:.1f}s", flush=True)

    seed_dirs: dict[int, Path] = {}
    results_by_seed: dict[str, Any] = {}
    passes = 0
    prog_oks = 0
    for s in seeds:
        rdir = find_seed_run_dir(output_root, s)
        if rdir is not None:
            seed_dirs[s] = rdir
            od = json.loads((rdir / "outcome.json").read_text(encoding="utf-8"))
            tok = bool(od.get("task_success", False))
            pok = bool(od.get("program_ok", False))
            passes += int(tok)
            prog_oks += int(pok)
            results_by_seed[str(s)] = {
                "seed": s,
                "run_dir": str(rdir),
                "program_ok": pok,
                "task_success": tok,
                "steps_executed": int(od.get("steps_executed", 0)),
                "termination_reason": str(od.get("termination_reason", "")),
            }
        else:
            results_by_seed[str(s)] = {
                "seed": s,
                "run_dir": None,
                "program_ok": False,
                "task_success": False,
                "steps_executed": 0,
                "termination_reason": "missing_artifact",
            }

    summary = {
        "program": str(program_path),
        "program_sha256": hashlib.sha256(program_path.read_bytes()).hexdigest(),
        "total_seeds": len(seeds),
        "passes": passes,
        "pass_rate": round(passes / max(1, len(seeds)), 4),
        "program_ok_count": prog_oks,
        "results": results_by_seed,
        "seed_dirs": seed_dirs,
    }
    (output_root / "sweep_summary.json").write_text(
        json.dumps({k: v for k, v in summary.items() if k != "seed_dirs"}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(
        f"  [Sweep Score] {program_path.name}: task_success={passes}/{len(seeds)} "
        f"({summary['pass_rate']*100:.1f}%), program_ok={prog_oks}/{len(seeds)}",
        flush=True,
    )
    return summary


def prepare_doc_pack(doc_dir: Path, aspire_root: Path) -> None:
    """Copy ONLY public API & artifact docs (NO shared skill library!)."""
    doc_dir.mkdir(parents=True, exist_ok=True)
    for doc_name in ("api-reference.md", "run-artifacts.md"):
        src = aspire_root / "docs" / doc_name
        if src.is_file():
            shutil.copyfile(src, doc_dir / doc_name)


FORBIDDEN_SANDBOX_BUILTINS = frozenset(
    {"RuntimeError", "getattr", "setattr", "hasattr", "isinstance", "issubclass", "type", "open", "eval", "exec"}
)


def audit_long_program(code_text: str, aspire_root: Path) -> tuple[bool, list[str]]:
    ok, issues = audit_generated_program(code_text, aspire_root)
    try:
        import ast

        tree = ast.parse(code_text)
        for sub in ast.walk(tree):
            if isinstance(sub, ast.Name) and sub.id in FORBIDDEN_SANDBOX_BUILTINS:
                issues.append(
                    f"Identifier '{sub.id}' at line {sub.lineno} is not in ASPIRE _SAFE_BUILTINS (use Exception/ValueError or try/except)"
                )
    except SyntaxError:
        pass
    return (ok and len(issues) == 0), issues


def _run_dsh_with_group_timeout(cmd: list[str], cwd: Path, timeout_s: int) -> bool:
    """Execute DSH in its own process group so a timeout kills the entire node/sub-process tree cleanly."""
    import signal

    kwargs: dict[str, Any] = {"cwd": str(cwd)}
    if hasattr(os, "setsid"):
        kwargs["start_new_session"] = True
    proc = subprocess.Popen(cmd, **kwargs)
    try:
        proc.wait(timeout=timeout_s)
        return True
    except subprocess.TimeoutExpired:
        try:
            if hasattr(os, "killpg"):
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            else:
                proc.kill()
        except Exception:
            pass
        return False


def invoke_dsh_codegen(
    *,
    prompt: str,
    cwd: Path,
    out_program: Path,
    aspire_root: Path,
    dsh_bin: str = "/home/amax/.npm-global/bin/dsh",
    timeout_s: int = 1600,
) -> tuple[float, bool, list[str]]:
    """Run `dsh --profile headless` to generate `out_program`, with 1 static validator retry if needed."""
    cwd.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    finished = _run_dsh_with_group_timeout(
        [dsh_bin, "--profile", "headless", prompt],
        cwd=cwd,
        timeout_s=timeout_s,
    )
    if not out_program.is_file():
        elapsed = round(time.time() - t0, 1)
        reason = "DSH codegen timed out before writing output" if not finished else "DSH exited without writing target file"
        print(f"  [WARN] {reason}: {out_program} ({elapsed}s)", flush=True)
        return elapsed, False, [reason]

    audit_ok, issues = audit_long_program(out_program.read_text(encoding="utf-8"), aspire_root)
    if not audit_ok:
        fix_prompt = (
            f"你生成的 `{out_program}` 未通过静态 `_ProgramValidator` 审计，违规项如下：\n"
            + "\n".join(f"  - {x}" for x in issues)
            + f"\n请立即修正上述语法/沙箱命名问题并覆盖保存到 `{out_program}`，不改变策略逻辑，写完立即结束。"
        )
        _run_dsh_with_group_timeout(
            [dsh_bin, "--profile", "headless", fix_prompt],
            cwd=cwd,
            timeout_s=360,
        )
        audit_ok, issues = audit_long_program(out_program.read_text(encoding="utf-8"), aspire_root)

    elapsed = round(time.time() - t0, 1)
    return elapsed, audit_ok, issues


def run_stage0_shared(
    *,
    task_cfg: dict[str, Any],
    task_root: Path,
    aspire_root: Path,
    gpu: int,
) -> tuple[Path, dict[str, Any]]:
    """Execute full Stage 0 (`scene_snapshot -> prompt_probe -> task_analysis + v00_initial.py -> 15 dev seeds`)."""
    s0_dir = task_root / "stage0"
    docs_dir = s0_dir / "docs"
    prepare_doc_pack(docs_dir, aspire_root)

    v00_prog = s0_dir / "code" / "v00_initial.py"
    v00_prog.parent.mkdir(parents=True, exist_ok=True)

    # 0a. Run initial scene_snapshot.py on first dev seed 51
    snap_script = aspire_root / ".claude/skills/iterative-debugging/scripts/scene_snapshot.py"
    snap_sweep = run_resumable_sweep(
        aspire_root=aspire_root,
        gpu=gpu,
        benchmark=task_cfg["benchmark"],
        suite=task_cfg["suite"],
        task_id=task_cfg["task_id"],
        program_path=snap_script,
        seeds=[51],
        output_root=s0_dir / "explore_snapshot",
        max_steps=2000,
        workers=1,
    )
    snap_rdir = snap_sweep["seed_dirs"][51]

    # 0b. Generate & run SAM3 prompt probe on seed 51 (following task-exploration.md!)
    probe_prog = s0_dir / "code" / "probe_prompts.py"
    if not probe_prog.is_file():
        shutil.copyfile(snap_script, s0_dir / "code" / "scene_snapshot_template.py")
        probe_prompt = (
            f"你是 ASPIRE Stage 0 场景探索开发者（本次实验严格禁用共享技能库，严禁访问任何外部目录或 skills/*.md）。\n"
            f"工作目录：{s0_dir}\n"
            f"公开文档：{docs_dir / 'api-reference.md'}、{docs_dir / 'run-artifacts.md'}\n"
            f"初始场景快照回合目录（请读取其中的 `source/program-result.json` 与 `media/keyframes/` 相机图像）：{snap_rdir}\n"
            f"参考模板：{s0_dir / 'code/scene_snapshot_template.py'}\n\n"
            f"请根据相机画面与权威任务指令，编写一个只做公开感知探测与三维点云几何统计（不移动机械臂执行任务）的探针程序写入：{probe_prog}\n"
            "探测重点：测试能够准确分割任务涉及的所有目标物体、抽屉把手/面板或层级的多个候选 SAM3 文本 prompt，并将每个候选的得分、像素框与 `mask_to_point_cloud` 三维范围记录到 `result` 中。\n"
            f"{SANDBOX_RULES_REMINDER}\n写完 `{probe_prog}` 后立即返回。"
        )
        invoke_dsh_codegen(
            prompt=probe_prompt,
            cwd=s0_dir,
            out_program=probe_prog,
            aspire_root=aspire_root,
            timeout_s=600,
        )

    probe_sweep = run_resumable_sweep(
        aspire_root=aspire_root,
        gpu=gpu,
        benchmark=task_cfg["benchmark"],
        suite=task_cfg["suite"],
        task_id=task_cfg["task_id"],
        program_path=probe_prog,
        seeds=[51],
        output_root=s0_dir / "explore_probe",
        max_steps=2000,
        workers=1,
    )
    probe_rdir = probe_sweep["seed_dirs"][51]

    # 0c. Generate task_analysis.md + v00_initial.py from Stage 0 exploration
    if not v00_prog.is_file():
        v00_prompt = (
            f"你是 ASPIRE Stage 0 初始策略开发者（严格禁用共享技能库，严禁读取任何外部目录、examples 或其他任务文件）。\n"
            f"公开 API 与产物文档：{docs_dir / 'api-reference.md'}、{docs_dir / 'run-artifacts.md'}\n"
            f"Stage 0 初始快照目录：{snap_rdir}\n"
            f"Stage 0 SAM3 提示词与点云探测结果目录（请仔细查看 `source/program-result.json` 与 `media/overlays/`）：{probe_rdir}\n\n"
            f"请完成以下两项输出：\n"
            f"1. 将简短场景分析写入 `{s0_dir / 'task_analysis.md'}`（记录任务语言、目标物体与抽屉层级关系、候选提示词、动作阶段设计、潜在遮挡/碰撞风险）。\n"
            f"2. 编写完整、泛化的初始长时程控制程序 `{v00_prog}`（注意仅使用公开感知 + PyRoKi 默认运动策略，不调用未启用的 GraspNet/cuRobo；严禁硬编码 seed 51 的坐标，所有位姿运行时从点云实时计算）。\n"
            f"{SANDBOX_RULES_REMINDER}\n写完两个文件后立即返回。"
        )
        invoke_dsh_codegen(
            prompt=v00_prompt,
            cwd=s0_dir,
            out_program=v00_prog,
            aspire_root=aspire_root,
            timeout_s=1200,
        )

    # 0d. Evaluate v00_initial.py on all 15 training seeds (51..65)
    v00_dev_sweep = run_resumable_sweep(
        aspire_root=aspire_root,
        gpu=gpu,
        benchmark=task_cfg["benchmark"],
        suite=task_cfg["suite"],
        task_id=task_cfg["task_id"],
        program_path=v00_prog,
        seeds=DEV_SEEDS,
        output_root=s0_dir / "dev_v00",
        max_steps=2000,
        workers=4,
    )
    return v00_prog, v00_dev_sweep


def link_readonly_Stage0_into_arm(arm_ws: Path, s0_dir: Path, aspire_root: Path) -> None:
    """Populate an isolated per-arm workspace (zero access to the other arm or shared skill library)."""
    arm_ws.mkdir(parents=True, exist_ok=True)
    prepare_doc_pack(arm_ws / "docs", aspire_root)
    (arm_ws / "code").mkdir(parents=True, exist_ok=True)
    if not (arm_ws / "code" / "v00_initial.py").is_file():
        shutil.copyfile(s0_dir / "code" / "v00_initial.py", arm_ws / "code" / "v00_initial.py")
    if (s0_dir / "task_analysis.md").is_file() and not (arm_ws / "task_analysis.md").is_file():
        shutil.copyfile(s0_dir / "task_analysis.md", arm_ws / "task_analysis.md")
    if not (arm_ws / "CHANGELOG.md").is_file():
        (arm_ws / "CHANGELOG.md").write_text("v00 — initial program from Stage 0 exploration\n", encoding="utf-8")

    # Symlink Stage 0 dev_v00 runs into arm_ws/runs/v00
    runs_v00 = arm_ws / "runs" / "v00"
    if not runs_v00.exists():
        runs_v00.parent.mkdir(parents=True, exist_ok=True)
        os.symlink(s0_dir / "dev_v00", runs_v00)


def run_arm_iterative_training(
    *,
    arm: str,  # "vanilla" | "ours"
    task_cfg: dict[str, Any],
    task_root: Path,
    s0_dir: Path,
    v00_prog: Path,
    v00_dev_sweep: dict[str, Any],
    aspire_root: Path,
    gpu: int,
    attributor: QuantitativeCausalAttributor,
    campaign_root: Path,
) -> dict[str, Any]:
    """Run up to 3 iterative debugging rounds across all 15 training seeds (`51..65`) for ``arm``."""
    arm_root = task_root / arm
    arm_ws = arm_root / "workspace"
    link_readonly_Stage0_into_arm(arm_ws, s0_dir, aspire_root)

    history_file = arm_root / "training_history.json"
    if history_file.is_file():
        history = json.loads(history_file.read_text(encoding="utf-8"))
    else:
        history = {"arm": arm, "versions": []}

    # Ensure v00 is recorded as version index 0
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

    # Iterative repair rounds v01 .. v03
    for r_idx in range(1, MAX_REPAIR_ROUNDS + 1):
        v_tag = f"v0{r_idx}"
        existing_v = next((v for v in history["versions"] if v["version"] == v_tag), None)
        if existing_v is not None:
            continue

        # Determine current best version so far
        if arm == "vanilla":
            best_so_far = max(history["versions"], key=lambda x: (x["passes"], x["program_ok_count"]))
            if best_so_far["passes"] >= len(DEV_SEEDS):
                print(f"  [{arm}] Already reached 15/15 on dev seeds; stopping early.", flush=True)
                break
        else:
            best_so_far = max(
                history["versions"],
                key=lambda x: (x.get("robust_selection_score", x["passes"]), x["passes"]),
            )
            if best_so_far["passes"] >= len(DEV_SEEDS) and best_so_far.get("fragile_passes_count", 0) == 0:
                print(f"  [{arm}] Reached 15/15 clean contract-verified passes; stopping early.", flush=True)
                break

        write_status(
            campaign_root,
            f"{task_cfg['slug']}:{arm}:{v_tag}",
            f"Generating {v_tag} from best={best_so_far['version']} ({best_so_far['passes']}/15)",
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
                "2. 阻抗/OSC 控制器下 `move_to_pose` 存在 2–4 cm 近失残差（尤其大角度转腕或接触时）属正常物理现象：请直接按实测末端位姿闭环推进目标位姿（预抓取 -> 抓取 -> 拉动/推合 -> 释放），切勿把常规运动切碎成数十个 2–3 cm 微步调用以免耗尽 2000 步预算。\n"
                "======================================================\n"
            )

        ver_history_lines = "\n".join(
            f"  - {v['version']}: dev_passes={v['passes']}/15, program_ok={v['program_ok_count']}/15, code={v['program']}, runs={arm_ws / 'runs' / v['version']}"
            for v in history["versions"]
        )
        repair_prompt = (
            f"你是 ASPIRE 长时程任务迭代修复开发者（实验组：{arm}，当前修复轮次：{v_tag} / 共 {MAX_REPAIR_ROUNDS} 轮）。\n"
            f"任务：{task_cfg['benchmark']} / {task_cfg['suite']} / task_{task_cfg['task_id']} — `{task_cfg['desc']}`\n"
            f"工作空间（仅允许读写此工作空间内文件，严格禁用共享技能库 skills/*.md、禁用其他任务或外部目录）：{arm_ws}\n"
            f"公开文档：{arm_ws / 'docs/api-reference.md'}、{arm_ws / 'docs/run-artifacts.md'}\n"
            f"场景分析与变更记录：{arm_ws / 'task_analysis.md'}、{arm_ws / 'CHANGELOG.md'}\n"
            f"已执行版本在 15 个训练种子（51..65）上的得分：\n{ver_history_lines}\n"
            f"当前最佳基线程序：`{best_so_far['program']}`（{best_so_far['passes']}/15 通过）"
            f"{extra_brief}\n"
            "请按失败模式（而非单一种子特化）分析训练集中失败回合的根本原因，在不破坏已通过种子的前提下编写下一版完整程序：\n"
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

    # Select final fix_code.py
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
        default="/data/ws/EAO/eao_contract_eval/round2_campaigns/full_15dev_50test",
    )
    parser.add_argument("--aspire-root", default="/home/amax/ws/EAO/ASPIRE")
    parser.add_argument("--gpu", type=int, default=3)
    parser.add_argument("--backend", default="dsh")
    args = parser.parse_args()

    campaign_root = Path(args.campaign_root)
    campaign_root.mkdir(parents=True, exist_ok=True)
    aspire_root = Path(args.aspire_root)

    backend = create_auto_backend(preferred=args.backend, cache_dir=campaign_root / "llm_cache")
    attributor = QuantitativeCausalAttributor(backend=backend)

    overall_summary: dict[str, Any] = {
        "campaign_root": str(campaign_root),
        "protocol": {
            "dev_seeds": "51..65 (15 seeds)",
            "heldout_test_seeds": "1..50 (50 seeds)",
            "stage0_enabled": True,
            "shared_skill_library_enabled": False,
            "max_repair_rounds": MAX_REPAIR_ROUNDS,
            "max_steps": 2000,
        },
        "tasks": {},
    }

    for t_cfg in ROUND2_TASKS:
        slug = t_cfg["slug"]
        t_root = campaign_root / slug
        t_root.mkdir(parents=True, exist_ok=True)

        write_status(campaign_root, f"{slug}:stage0", "Running Stage 0 exploration & initial v00 15-seed sweep")
        v00_prog, v00_dev = run_stage0_shared(
            task_cfg=t_cfg,
            task_root=t_root,
            aspire_root=aspire_root,
            gpu=args.gpu,
        )

        # Run Native ASPIRE (vanilla) 15-seed iterative training
        van_hist = run_arm_iterative_training(
            arm="vanilla",
            task_cfg=t_cfg,
            task_root=t_root,
            s0_dir=t_root / "stage0",
            v00_prog=v00_prog,
            v00_dev_sweep=v00_dev,
            aspire_root=aspire_root,
            gpu=args.gpu,
            attributor=attributor,
            campaign_root=campaign_root,
        )

        # Run Our Method (ours) 15-seed iterative training
        ours_hist = run_arm_iterative_training(
            arm="ours",
            task_cfg=t_cfg,
            task_root=t_root,
            s0_dir=t_root / "stage0",
            v00_prog=v00_prog,
            v00_dev_sweep=v00_dev,
            aspire_root=aspire_root,
            gpu=args.gpu,
            attributor=attributor,
            campaign_root=campaign_root,
        )

        # Run Full 50-Seed Held-Out Evaluations (v00 initial + vanilla fix_code + ours fix_code)
        write_status(campaign_root, f"{slug}:heldout50_v00", "Running 50-seed test sweep for v00_initial.py")
        v00_test = run_resumable_sweep(
            aspire_root=aspire_root,
            gpu=args.gpu,
            benchmark=t_cfg["benchmark"],
            suite=t_cfg["suite"],
            task_id=t_cfg["task_id"],
            program_path=v00_prog,
            seeds=HELDOUT_SEEDS,
            output_root=t_root / "heldout50_v00",
            max_steps=2000,
            workers=4,
        )

        van_fix = t_root / "vanilla" / "fix_code.py"
        if van_hist["selected_sha256"] == v00_dev["program_sha256"]:
            van_test = v00_test
        else:
            write_status(campaign_root, f"{slug}:heldout50_vanilla", "Running 50-seed test sweep for vanilla/fix_code.py")
            van_test = run_resumable_sweep(
                aspire_root=aspire_root,
                gpu=args.gpu,
                benchmark=t_cfg["benchmark"],
                suite=t_cfg["suite"],
                task_id=t_cfg["task_id"],
                program_path=van_fix,
                seeds=HELDOUT_SEEDS,
                output_root=t_root / "heldout50_vanilla",
                max_steps=2000,
                workers=4,
            )

        ours_fix = t_root / "ours" / "fix_code.py"
        if ours_hist["selected_sha256"] == v00_dev["program_sha256"]:
            ours_test = v00_test
        elif ours_hist["selected_sha256"] == van_hist["selected_sha256"]:
            ours_test = van_test
        else:
            write_status(campaign_root, f"{slug}:heldout50_ours", "Running 50-seed test sweep for ours/fix_code.py")
            ours_test = run_resumable_sweep(
                aspire_root=aspire_root,
                gpu=args.gpu,
                benchmark=t_cfg["benchmark"],
                suite=t_cfg["suite"],
                task_id=t_cfg["task_id"],
                program_path=ours_fix,
                seeds=HELDOUT_SEEDS,
                output_root=t_root / "heldout50_ours",
                max_steps=2000,
                workers=4,
            )

        task_summary = {
            "task": f"{t_cfg['benchmark']}/{t_cfg['suite']}/task_{t_cfg['task_id']}",
            "instruction": t_cfg["desc"],
            "v00_initial": {
                "dev_15": f"{v00_dev['passes']}/15 ({v00_dev['pass_rate']*100:.1f}%)",
                "test_50": f"{v00_test['passes']}/50 ({v00_test['pass_rate']*100:.1f}%)",
                "dev_passes": v00_dev["passes"],
                "test_passes": v00_test["passes"],
            },
            "vanilla": {
                "selected_version": van_hist["selected_version"],
                "repair_codegen_s": van_hist["total_repair_codegen_s"],
                "dev_progression": [f"{v['version']}:{v['passes']}/15" for v in van_hist["versions"]],
                "dev_15": f"{van_hist['selected_dev_passes']}/15 ({van_hist['selected_dev_passes']/15*100:.1f}%)",
                "test_50": f"{van_test['passes']}/50 ({van_test['pass_rate']*100:.1f}%)",
                "dev_passes": van_hist["selected_dev_passes"],
                "test_passes": van_test["passes"],
            },
            "ours": {
                "selected_version": ours_hist["selected_version"],
                "repair_codegen_s": ours_hist["total_repair_codegen_s"],
                "dev_progression": [f"{v['version']}:{v['passes']}/15" for v in ours_hist["versions"]],
                "dev_15": f"{ours_hist['selected_dev_passes']}/15 ({ours_hist['selected_dev_passes']/15*100:.1f}%)",
                "test_50": f"{ours_test['passes']}/50 ({ours_test['pass_rate']*100:.1f}%)",
                "dev_passes": ours_hist["selected_dev_passes"],
                "test_passes": ours_test["passes"],
            },
        }
        overall_summary["tasks"][slug] = task_summary
        (campaign_root / "round2_summary.json").write_text(
            json.dumps(overall_summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    write_status(campaign_root, "complete", "All Stage 0, 15-seed training, and 50-seed test evaluations finished!", overall_summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
