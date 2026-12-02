"""Group A Baseline: Vanilla Single-Pass Multimodal LLM/VLM Flat-Trace Diagnosis.

Uses the EXACT SAME ``LLMBackend`` (same model, same vision capability) as ``Ours-ZeroShot``,
feeding numbered ``program.py``, blinded ``outcome`` (``program_ok``, ``steps_executed``, ``error`` —
strictly withholding ``task_success`` and ``termination_reason == "task_succeeded"``), flat public API
call logs, ``program-result.json`` excerpt, and initial/mid/final camera keyframes.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.attributor import AttributionReport
from step0_attribution.core.loader import LoadedRun
from step0_attribution.core.stage_binder import PlannedStage

from .llm_backends import LLMBackend


def _numbered_source_excerpt(source: str, max_lines: int = 180) -> str:
    lines = source.splitlines()
    if len(lines) <= max_lines:
        return "\n".join(f"{i+1:4d}: {ln}" for i, ln in enumerate(lines))
    head = [f"{i+1:4d}: {lines[i]}" for i in range(60)]
    tail = [f"{i+1:4d}: {lines[i]}" for i in range(len(lines) - 110, len(lines))]
    return "\n".join(head + [f" ... ({len(lines) - 170} helper lines omitted) ..."] + tail)


class VanillaLLMFlatBaseline:
    """Strong flat-trace + keyframe LLM/VLM baseline without Stage contracts or Readiness DAG."""

    def __init__(self, backend: LLMBackend) -> None:
        self.backend = backend

    def diagnose(self, run: LoadedRun, stages: list[PlannedStage]) -> AttributionReport:
        del stages  # Vanilla baseline does NOT get StageBinder abstractions or Readiness DAG!
        blinded_outcome = {
            "program_ok": bool(run.outcome.get("program_ok", True)),
            "steps_executed": int(run.outcome.get("steps_executed") or len(run.steps) or 0),
            "error": run.outcome.get("error"),
        }

        call_rows: list[str] = []
        for c in run.top_calls[:45]:
            err_s = f", pos_err_m={c.final_position_error_m:.4f}" if c.final_position_error_m is not None else ""
            jaw_s = (
                f", jaw={c.step_slice.jaw_start:.3f}->{c.step_slice.jaw_end:.3f}"
                if c.step_slice is not None
                else ""
            )
            msg_s = f", err_msg={c.error_message!r}" if c.error_message else ""
            call_rows.append(f"#{c.call_order:02d} {c.name}: ok={c.ok}{err_s}{jaw_s}{msg_s}")

        imgs: list[Path] = []
        if run.keyframes:
            indices = sorted({0, len(run.keyframes) // 2, len(run.keyframes) - 1})
            for idx in indices:
                png = run.keyframes[idx].camera_pngs.get("agentview")
                if png is not None and png.is_file() and png not in imgs:
                    imgs.append(png)

        prog_res_excerpt = json.dumps(run.program_result, default=str)[:1400]

        sys_prompt = (
            "You are a Robotics Debugging Agent inspecting a single episode's source code, flat tool trace, "
            "and camera keyframes (blinded to ground-truth task_success). Determine whether the robot succeeded "
            "or failed, and if it failed, identify the root-cause phase and code line span."
        )
        user_prompt = (
            f"ROLE: VANILLA_FLAT_DIAGNOSIS\n"
            f"TASK_INSTRUCTION: {run.task_language}\n"
            f"BLINDED_OUTCOME: {json.dumps(blinded_outcome)}\n\n"
            f"FLAT_API_TRACE ({len(run.top_calls)} calls total):\n"
            + ("\n".join(call_rows) if call_rows else "(0 public API calls executed)")
            + f"\n\nPROGRAM_RESULT_EXCERPT:\n{prog_res_excerpt}\n\n"
            f"NUMBERED_PROGRAM_SOURCE:\n```python\n{_numbered_source_excerpt(run.program_source)}\n```\n\n"
            "Valid phase labels: `program_init`, `perceive`, `approach`, `acquire`, `manipulate`, or `none` (if healthy success).\n"
            "Output strict JSON:\n"
            '{"has_fault": true|false, "symptom_phase": "...", "root_cause_phase": "...", '
            '"root_cause_lines": [start_line, end_line], "detected_fault_phases": ["..."], '
            '"decisive_evidence": "...", "verifiable_fix_hypothesis": "..."}'
        )

        ans = self.backend.complete_json(
            role_tag="vanilla_flat",
            system_prompt=sys_prompt,
            user_prompt=user_prompt,
            images=imgs,
        )
        has_fault = bool(ans.get("has_fault", False))
        raw_lines = ans.get("root_cause_lines") or [0, 0]
        if isinstance(raw_lines, list) and len(raw_lines) >= 2:
            line_span = (int(raw_lines[0]), int(raw_lines[1]))
        else:
            line_span = (0, 0)

        rc_phase = str(ans.get("root_cause_phase") or ("program_init" if has_fault else "none"))
        sym_phase = str(ans.get("symptom_phase") or rc_phase)
        det_phases = [str(x) for x in (ans.get("detected_fault_phases") or ([rc_phase] if has_fault else []))]

        return AttributionReport(
            method="GroupA_Vanilla_LLM_Flat",
            has_fault=has_fault,
            symptom_phase=sym_phase if has_fault else "none",
            root_cause_phase=rc_phase if has_fault else "none",
            root_cause_stage_id=f"flat_{rc_phase}" if has_fault else "none",
            root_cause_lines=line_span if has_fault else (0, 0),
            detected_fault_phases=det_phases if has_fault else [],
            contract_escape_triggered=False,
            decisive_evidence=str(ans.get("decisive_evidence") or ""),
            verifiable_fix_hypothesis=str(ans.get("verifiable_fix_hypothesis") or "none"),
            stage_table=[],
        )
