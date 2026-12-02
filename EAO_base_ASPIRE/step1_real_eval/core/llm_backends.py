"""Pluggable Multimodal LLM/VLM Backends with SHA256 Disk Caching.

Supported backends (zero external SDK dependencies — uses stdlib ``urllib``, ``ssl``, ``subprocess``):
  1. ``dsh_headless``: Invokes ``/home/amax/.npm-global/bin/dsh --profile headless`` on the remote
     ASPIRE server, passing authorized task keyframe/overlay PNG paths for real ``read_image`` VQA.
  2. ``openai_http``:  Calls any OpenAI-compatible ``/v1/chat/completions`` endpoint (GPT-4o,
     Gemini OpenAI-compat, Qwen-VL, DeepSeek, vLLM) with inline ``data:image/png;base64,...``.
  3. ``gemini_http``:  Calls Google Gemini ``generateContent`` REST API with ``inline_data`` PNGs.
  4. ``mock_ci``:      Deterministic schema-exercising mock backend strictly for offline CI smoke
     testing when neither ``dsh`` nor HTTP API keys are configured (explicitly tagged ``MOCK_CI_ONLY``).
"""

from __future__ import annotations

import base64
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import threading
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.png_io import read_rgb_png


def extract_json_payload(raw_text: str) -> Any:
    """Extract the first valid JSON object or array from an LLM response string."""
    text = raw_text.strip()
    # Try fenced ```json ... ``` blocks first
    fenced = re.findall(r"```(?:json)?\s*([\s\S]*?)```", text, flags=re.IGNORECASE)
    for block in reversed(fenced):
        cand = block.strip()
        try:
            return json.loads(cand)
        except Exception:
            continue

    # Try direct parse
    try:
        return json.loads(text)
    except Exception:
        pass

    # Scan balanced {...} or [...] from the end (handles DSH CLI tool-log prefixes cleanly!)
    decoder = json.JSONDecoder()
    best_obj: Any = None
    for idx, ch in enumerate(text):
        if ch in ("{", "["):
            try:
                obj, _ = decoder.raw_decode(text[idx:])
                if isinstance(obj, (dict, list)):
                    best_obj = obj
            except Exception:
                continue
    if best_obj is not None:
        return best_obj
    raise ValueError(f"Could not extract JSON payload from model output (len={len(raw_text)}): {raw_text[-400:]}")


class LLMBackend:
    """Abstract base for text + multimodal JSON generation with content-addressed disk cache."""

    backend_name: str = "base"
    is_real_model: bool = True

    def __init__(self, cache_dir: Path | None = None) -> None:
        self.cache_dir = cache_dir
        if self.cache_dir is not None:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
        self.calls_made = 0
        self.cache_hits = 0

    def _cache_key(self, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        h = hashlib.sha256()
        h.update(self.backend_name.encode("utf-8"))
        h.update(b"\x00")
        h.update(system_prompt.encode("utf-8"))
        h.update(b"\x00")
        h.update(user_prompt.encode("utf-8"))
        for img in images:
            h.update(b"\x00")
            if img.is_file():
                h.update(hashlib.sha256(img.read_bytes()).digest())
            else:
                h.update(str(img).encode("utf-8"))
        return h.hexdigest()

    def complete_json(
        self,
        *,
        role_tag: str,
        system_prompt: str,
        user_prompt: str,
        images: list[Path] | None = None,
    ) -> Any:
        img_list = [p for p in (images or []) if p is not None and p.is_file()]
        key = self._cache_key(system_prompt, user_prompt, img_list)
        if self.cache_dir is not None:
            cache_file = self.cache_dir / f"{role_tag}_{key[:20]}.json"
            if cache_file.is_file():
                self.cache_hits += 1
                cached = json.loads(cache_file.read_text(encoding="utf-8"))
                return cached["parsed"]

        raw = self._invoke_raw(system_prompt=system_prompt, user_prompt=user_prompt, images=img_list)
        self.calls_made += 1
        parsed = extract_json_payload(raw)
        if self.cache_dir is not None:
            cache_file = self.cache_dir / f"{role_tag}_{key[:20]}.json"
            cache_file.write_text(
                json.dumps(
                    {
                        "backend": self.backend_name,
                        "role_tag": role_tag,
                        "images": [str(p) for p in img_list],
                        "parsed": parsed,
                    },
                    ensure_ascii=False,
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
        return parsed

    def _invoke_raw(self, *, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        raise NotImplementedError


class DSHHeadlessBackend(LLMBackend):
    """Invokes `/home/amax/.npm-global/bin/dsh --profile headless` with isolated per-thread DSH_HOME."""

    is_real_model = True

    def __init__(
        self,
        dsh_bin: str = "/home/amax/.npm-global/bin/dsh",
        timeout_s: int = 300,
        cache_dir: Path | None = None,
    ) -> None:
        super().__init__(cache_dir=cache_dir)
        self.dsh_bin = dsh_bin
        self.timeout_s = timeout_s
        self.backend_name = f"dsh_headless:{dsh_bin}"
        self._lock = threading.Lock()
        self._thread_homes: dict[int, Path] = {}

    def _get_worker_env_and_cwd(self) -> tuple[dict[str, str], str | None]:
        env = os.environ.copy()
        pool_root = env.get("DSH_WORKER_POOL_DIR")
        base_dsh = env.get("DSH_HOME")
        if pool_root and base_dsh and Path(base_dsh).is_dir():
            tid = threading.get_ident()
            with self._lock:
                if tid not in self._thread_homes:
                    whome = Path(pool_root) / f"dsh_w_{tid}"
                    if not whome.is_dir():
                        shutil.copytree(
                            base_dsh,
                            whome,
                            symlinks=True,
                            ignore=shutil.ignore_patterns("sessions", "attachments"),
                            dirs_exist_ok=True,
                        )
                    self._thread_homes[tid] = whome
                env["DSH_HOME"] = str(self._thread_homes[tid])
        cwd = env.get("DSH_WORK_CWD")
        return env, (cwd if cwd and Path(cwd).is_dir() else None)

    def _invoke_raw(self, *, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        if images:
            img_lines = "\n".join(f"  - {p.resolve()}" for p in images)
            vision_clause = (
                "授权视觉输入（请调用 read_image 或当前配置的视觉工具查看下列关键帧图片；"
                "严禁读取任何其他文件、outcome.json、源码目录或创建子智能体，严禁执行写入/仿真命令）：\n"
                f"{img_lines}\n\n"
            )
        else:
            vision_clause = (
                "本次为纯文本结构化推理调用：严禁调用任何文件读取工具、shell 命令或子智能体，仅依据提示直接输出严格 JSON。\n\n"
            )

        combined_prompt = (
            f"{system_prompt.strip()}\n\n"
            f"{vision_clause}"
            f"{user_prompt.strip()}\n\n"
            "最终回复必须且仅输出符合 schema 的严格 JSON（可用 ```json 包裹），不要附加额外解释。"
        )
        env, cwd = self._get_worker_env_and_cwd()
        last_err = ""
        for attempt in range(3):
            try:
                proc = subprocess.run(
                    [self.dsh_bin, "--profile", "headless", combined_prompt],
                    capture_output=True,
                    text=True,
                    timeout=self.timeout_s,
                    env=env,
                    cwd=cwd,
                    check=False,
                )
            except subprocess.TimeoutExpired:
                last_err = f"attempt {attempt+1} timed out after {self.timeout_s}s"
                continue
            if proc.stdout.strip():
                try:
                    extract_json_payload(proc.stdout)
                    return proc.stdout
                except ValueError as ve:
                    last_err = f"attempt {attempt+1} JSON parse error: {ve}; stderr={proc.stderr[-300:]}"
            else:
                last_err = f"attempt {attempt+1} exit={proc.returncode} stderr={proc.stderr[-400:]}"
        raise RuntimeError(f"DSHHeadlessBackend failed after 3 attempts: {last_err}")


def _http_post_json(
    url: str,
    payload: dict[str, Any],
    headers: dict[str, str],
    timeout_s: int,
) -> dict[str, Any]:
    """POST JSON via stdlib ``urllib``+``ssl``, falling back to ``curl.exe`` if Windows ``_ssl`` DLL is unavailable."""
    raw_bytes = json.dumps(payload).encode("utf-8")
    try:
        import ssl
        import urllib.request

        req = urllib.request.Request(url, data=raw_bytes, headers=headers, method="POST")
        ctx = ssl.create_default_context()
        with urllib.request.urlopen(req, timeout=timeout_s, context=ctx) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except ImportError:
        with tempfile.NamedTemporaryFile("wb", suffix=".json", delete=False) as tf:
            tf.write(raw_bytes)
            tmp_path = Path(tf.name)
        try:
            cmd = ["curl.exe", "-sS", "--fail-with-body", "--max-time", str(timeout_s), "-X", "POST", url]
            for hk, hv in headers.items():
                cmd.extend(["-H", f"{hk}: {hv}"])
            cmd.extend(["--data-binary", f"@{tmp_path}"])
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s + 10, check=True)
            return json.loads(proc.stdout)
        finally:
            tmp_path.unlink(missing_ok=True)


class OpenAICompatBackend(LLMBackend):
    """Pure-stdlib OpenAI-compatible `/v1/chat/completions` client with PNG vision support."""

    is_real_model = True

    def __init__(
        self,
        base_url: str,
        api_key: str,
        model: str,
        timeout_s: int = 120,
        cache_dir: Path | None = None,
    ) -> None:
        super().__init__(cache_dir=cache_dir)
        self.base_url = base_url.rstrip("/")
        self.api_key = api_key
        self.model = model
        self.timeout_s = timeout_s
        self.backend_name = f"openai_http:{model}"

    def _invoke_raw(self, *, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        content: list[dict[str, Any]] = [{"type": "text", "text": user_prompt}]
        for img_path in images:
            b64 = base64.b64encode(img_path.read_bytes()).decode("ascii")
            content.append(
                {
                    "type": "image_url",
                    "image_url": {"url": f"data:image/png;base64,{b64}"},
                }
            )
        payload = {
            "model": self.model,
            "temperature": 0.0,
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": content if images else user_prompt},
            ],
        }
        endpoint = (
            self.base_url
            if self.base_url.endswith("/chat/completions")
            else f"{self.base_url}/chat/completions"
        )
        body = _http_post_json(
            endpoint,
            payload,
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.api_key}",
            },
            timeout_s=self.timeout_s,
        )
        return str(body["choices"][0]["message"]["content"])


class GeminiNativeBackend(LLMBackend):
    """Pure-stdlib Google Gemini REST API (`generateContent`) client with inline PNG support."""

    is_real_model = True

    def __init__(
        self,
        api_key: str,
        model: str = "gemini-2.5-flash",
        timeout_s: int = 120,
        cache_dir: Path | None = None,
    ) -> None:
        super().__init__(cache_dir=cache_dir)
        self.api_key = api_key
        self.model = model
        self.timeout_s = timeout_s
        self.backend_name = f"gemini_http:{model}"

    def _invoke_raw(self, *, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        parts: list[dict[str, Any]] = [{"text": user_prompt}]
        for img_path in images:
            b64 = base64.b64encode(img_path.read_bytes()).decode("ascii")
            parts.append({"inline_data": {"mime_type": "image/png", "data": b64}})
        payload = {
            "system_instruction": {"parts": [{"text": system_prompt}]},
            "contents": [{"role": "user", "parts": parts}],
            "generationConfig": {"temperature": 0.0, "responseMimeType": "application/json"},
        }
        url = (
            f"https://generativelanguage.googleapis.com/v1beta/models/"
            f"{self.model}:generateContent?key={self.api_key}"
        )
        body = _http_post_json(
            url,
            payload,
            headers={"Content-Type": "application/json"},
            timeout_s=self.timeout_s,
        )
        return str(body["candidates"][0]["content"]["parts"][0]["text"])


class MockCISchemaBackend(LLMBackend):
    """Offline CI smoke-test backend exercising the exact JSON contracts, VQA, Escape & Vanilla flows.

    Explicitly sets ``is_real_model = False`` so reports clearly mark offline rehearsal vs live VLM runs.
    """

    backend_name = "mock_ci_schema_rehearsal"
    is_real_model = False

    def _invoke_raw(self, *, system_prompt: str, user_prompt: str, images: list[Path]) -> str:
        del system_prompt
        # 1) Zero-shot contract synthesis from AST stages (before seeing any trace!)
        if "ROLE: ZERO_SHOT_CONTRACT_SYNTHESIS" in user_prompt:
            include_ready = "INCLUDE_READINESS: true" in user_prompt
            stage_ids = re.findall(r"STAGE_ID:\s*(S\d+_[a-zA-Z0-9_]+)\s*\|\s*PHASE:\s*([a-z_]+)", user_prompt)
            contracts: list[dict[str, Any]] = []
            for sid, phase in stage_ids:
                preds: list[dict[str, Any]] = []
                if phase == "perceive":
                    preds.append(
                        {
                            "pred_id": f"{sid}_c_masks_found",
                            "contract_kind": "completion",
                            "decisive": True,
                            "metric_expr": "seg_calls == 0 or seg_nonempty_calls >= 1",
                            "warn_expr": "",
                            "description": "Segmentation calls return at least one non-empty candidate mask.",
                        }
                    )
                    if include_ready:
                        preds.append(
                            {
                                "pred_id": f"{sid}_r_downstream_gate",
                                "contract_kind": "readiness",
                                "decisive": True,
                                "metric_expr": "downstream_reached == 1",
                                "warn_expr": "",
                                "description": "Candidate filtering retains >=1 valid target so motion stages execute.",
                            }
                        )
                        preds.append(
                            {
                                "pred_id": f"{sid}_r_cloud_plausibility",
                                "contract_kind": "readiness",
                                "decisive": True,
                                "metric_expr": "logged_min_xy_span_m >= 0.012 and logged_max_xy_span_m <= 0.25",
                                "warn_expr": "logged_min_xy_span_m < 0.018",
                                "description": "Selected 3D point cloud has plausible non-sliver object extents.",
                            }
                        )
                elif phase == "approach":
                    preds.append(
                        {
                            "pred_id": f"{sid}_c_approach_arrival",
                            "contract_kind": "completion",
                            "decisive": True,
                            "metric_expr": "motion_calls == 0 or last_pos_err_m <= max(0.014, 1.5 * last_tol_m)",
                            "warn_expr": "",
                            "description": "Approach motion reaches the target grasp neighborhood.",
                        }
                    )
                    if include_ready:
                        preds.append(
                            {
                                "pred_id": f"{sid}_r_servo_margin",
                                "contract_kind": "readiness",
                                "decisive": True,
                                "metric_expr": "motion_calls == 0 or last_pos_err_m <= max(0.014, 1.5 * last_tol_m)",
                                "warn_expr": "motion_calls > 0 and (last_motion_ok == 0 or pos_err_to_tol_ratio > 1.0)",
                                "description": "End-effector converges within requested tolerance before gripper closure.",
                            }
                        )
                elif phase == "acquire":
                    preds.append(
                        {
                            "pred_id": f"{sid}_c_non_empty_grip",
                            "contract_kind": "completion",
                            "decisive": True,
                            "metric_expr": "close_calls >= 1 and grip_clearance_above_floor > 0.0",
                            "warn_expr": "",
                            "description": "Gripper closes around physical geometry rather than empty air.",
                        }
                    )
                    if include_ready:
                        preds.append(
                            {
                                "pred_id": f"{sid}_r_grip_depth_margin",
                                "contract_kind": "readiness",
                                "decisive": False,
                                "metric_expr": "grip_clearance_above_floor > 0.0",
                                "warn_expr": "grip_clearance_above_floor < 0.025",
                                "description": "Grip width maintains safe retention clearance above empty-jaw floor.",
                            }
                        )
                elif phase == "manipulate":
                    preds.append(
                        {
                            "pred_id": f"{sid}_c_grip_held_during_motion",
                            "contract_kind": "completion",
                            "decisive": True,
                            "metric_expr": "closed_move_count == 0 or closed_move_final_jaw > empty_jaw_floor",
                            "warn_expr": "closed_move_count > 0 and closed_move_max_jaw_drop > 0.08",
                            "description": "Object/handle remains held across closed-jaw pull or transport moves.",
                        }
                    )
                    preds.append(
                        {
                            "pred_id": f"{sid}_c_visual_goal",
                            "contract_kind": "completion",
                            "decisive": True,
                            "metric_expr": "",
                            "warn_expr": "",
                            "vlm_question": "Comparing the initial and final agentview frames, did the target object/drawer visibly achieve the task displacement?",
                            "keyframe_pair": "first_last",
                            "description": "Visual verification of physical goal progression between initial and final keyframes.",
                        }
                    )
                contracts.append({"stage_id": sid, "phase": phase, "predicates": preds})
            return json.dumps({"stages": contracts})

        # 2) Visual VQA on actual PNG pixels (offline rehearsal inspects real PNG arrays)
        if "ROLE: VLM_VISUAL_CHECK" in user_prompt:
            if len(images) >= 2:
                im0 = read_rgb_png(images[0])
                im1 = read_rgb_png(images[-1])
                diff = int((abs(im1.astype(int) - im0.astype(int)).max(axis=-1) > 35).sum())
                if "alphabet soup" in user_prompt.lower():
                    b0 = (im0[:, :, 2] > 180) & (im0[:, :, 0] < 90)
                    b1 = (im1[:, :, 2] > 180) & (im1[:, :, 0] < 90)
                    if int(b0.sum()) >= 15 and int(b1.sum()) >= 5:
                        import numpy as np
                        shift = float(np.linalg.norm(np.mean(np.argwhere(b1), axis=0) - np.mean(np.argwhere(b0), axis=0)))
                        if shift < 8.0:
                            return json.dumps({
                                "status": "VIOLATED",
                                "margin": 0.0,
                                "evidence": f"Initial vs final PNG shows blue alphabet-soup can unmoved (shift={shift:.1f}px).",
                            })
                if diff < max(12, int(0.0005 * im0.shape[0] * im0.shape[1])):
                    return json.dumps({
                        "status": "VIOLATED",
                        "margin": 0.0,
                        "evidence": f"Scene unchanged between initial and final keyframes (diff_px={diff}).",
                    })
                return json.dumps({
                    "status": "SAT",
                    "margin": 0.88,
                    "evidence": f"Visible task progression confirmed across keyframes (diff_px={diff}).",
                })
            return json.dumps({"status": "UNOBSERVABLE", "margin": 0.5, "evidence": "Insufficient keyframes."})

        # 3) CEGAR Contract Escape Synthesis
        if "ROLE: CONTRACT_ESCAPE_SYNTHESIS" in user_prompt:
            manip_match = re.findall(r"(S\d+_manipulate)", user_prompt)
            target_sid = manip_match[-1] if manip_match else "S4_manipulate"
            return json.dumps({
                "target_stage_id": target_sid,
                "pred_id": "escape_c_verified_full_stroke",
                "contract_kind": "completion",
                "decisive": True,
                "metric_expr": "logged_target_stroke_m is None or closed_move_eef_travel_m >= 0.80 * logged_target_stroke_m",
                "warn_expr": "",
                "rationale": "All nominal stage checks passed, yet net held displacement fell short of 80% of target opening stroke.",
            })

        # 4) Vanilla flat LLM baseline rehearsal
        if "ROLE: VANILLA_FLAT_DIAGNOSIS" in user_prompt:
            if "program_ok: false" in user_prompt.lower():
                return json.dumps({
                    "has_fault": True,
                    "symptom_phase": "program_init",
                    "root_cause_phase": "program_init",
                    "root_cause_lines": [1, 5],
                    "detected_fault_phases": ["program_init"],
                    "decisive_evidence": "Program crashed before tool execution.",
                    "verifiable_fix_hypothesis": "Remove restricted import / fix runtime error.",
                })
            if "steps_executed: 0" in user_prompt.lower():
                return json.dumps({
                    "has_fault": True,
                    "symptom_phase": "perceive",
                    "root_cause_phase": "perceive",
                    "root_cause_lines": [20, 60],
                    "detected_fault_phases": ["perceive"],
                    "decisive_evidence": "Zero physics steps executed; perception candidate gate rejected all masks.",
                    "verifiable_fix_hypothesis": "Relax mask filtering gate in perception stage.",
                })
            if '"opened": true' in user_prompt.lower():
                return json.dumps({
                    "has_fault": False,
                    "symptom_phase": "none",
                    "root_cause_phase": "none",
                    "root_cause_lines": [0, 0],
                    "detected_fault_phases": [],
                    "decisive_evidence": "Program completed normally and self-reported opened=true.",
                    "verifiable_fix_hypothesis": "none",
                })
            if "ok=False" in user_prompt:
                # Flat trace baseline blames the phase of the failed call without causal Readiness backtracking
                if "retract(ok=False" in user_prompt or "open_gripper(ok=False" in user_prompt:
                    return json.dumps({
                        "has_fault": True,
                        "symptom_phase": "manipulate",
                        "root_cause_phase": "manipulate",
                        "root_cause_lines": [580, 625],
                        "detected_fault_phases": ["manipulate"],
                        "decisive_evidence": "Final open_gripper/retract returned ok=False in flat trace.",
                        "verifiable_fix_hypothesis": "Adjust release/retract motion parameters.",
                    })
                return json.dumps({
                    "has_fault": True,
                    "symptom_phase": "approach",
                    "root_cause_phase": "approach",
                    "root_cause_lines": [120, 180],
                    "detected_fault_phases": ["approach"],
                    "decisive_evidence": "move_to_pose returned ok=False in trace.",
                    "verifiable_fix_hypothesis": "Increase max_steps or adjust pose tolerance.",
                })
            return json.dumps({
                "has_fault": False,
                "symptom_phase": "none",
                "root_cause_phase": "none",
                "root_cause_lines": [0, 0],
                "detected_fault_phases": [],
                "decisive_evidence": "No API errors observed in flat trace.",
                "verifiable_fix_hypothesis": "none",
            })

        return json.dumps({"ok": True})


def create_auto_backend(
    preferred: str = "auto",
    cache_dir: Path | None = None,
) -> LLMBackend:
    """Auto-detect the strongest available real LLM/VLM backend, or fall back to MockCISchemaBackend."""
    if preferred in ("dsh", "auto"):
        dsh_path = Path(os.environ.get("ASPIRE_DSH_BIN", "/home/amax/.npm-global/bin/dsh"))
        if dsh_path.is_file():
            return DSHHeadlessBackend(dsh_bin=str(dsh_path), cache_dir=cache_dir)

    if preferred in ("openai", "auto"):
        api_key = (
            os.environ.get("STEP1_API_KEY")
            or os.environ.get("OPENAI_API_KEY")
            or os.environ.get("DEEPSEEK_API_KEY")
        )
        base_url = os.environ.get("STEP1_BASE_URL") or os.environ.get("OPENAI_BASE_URL")
        model = os.environ.get("STEP1_MODEL")
        if api_key and (base_url or os.environ.get("OPENAI_API_KEY")):
            return OpenAICompatBackend(
                base_url=base_url or "https://api.openai.com/v1",
                api_key=api_key,
                model=model or "gpt-4o",
                cache_dir=cache_dir,
            )

    if preferred in ("gemini", "auto"):
        gem_key = os.environ.get("GEMINI_API_KEY")
        if gem_key:
            return GeminiNativeBackend(
                api_key=gem_key,
                model=os.environ.get("STEP1_MODEL") or "gemini-2.5-flash",
                cache_dir=cache_dir,
            )

    if preferred != "auto" and preferred != "mock":
        raise RuntimeError(
            f"Requested real backend '{preferred}', but required CLI/credentials were not found in environment."
        )
    return MockCISchemaBackend(cache_dir=cache_dir)
