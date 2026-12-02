"""One-Command Remote Deployer & Live Experiment Runner (`172.130.0.5`).

Packages ``step0_attribution`` and ``step1_real_eval`` into a clean portable tarball
``step1_real_eval/dist/eao_step1_bundle.tar.gz``, uploads it to
``/home/amax/ws/EAO/ASPIRE/experiments/eao_contract_eval/`` (using Paramiko or native Windows
OpenSSH ``ssh.exe``/``scp.exe`` when ``_rust`` DLL is unavailable in sandbox), executes:
  1. Step 1A: 22-episode Real MuJoCo+SAM3 Zero-Shot LLM/VLM Attribution Benchmark via ``dsh --profile headless``
  2. Step 1B (optional ``--run-online-ab``): Live Closed-Loop Skill Repair A/B on ``libero_goal_swap/task_0``
and downloads generated JSON/Markdown reports back into ``E:\\EAO\\step1_real_eval\\results\\``.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import posixpath
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
sys.path.insert(0, str(WORKSPACE / ".deploy-tools"))

REMOTE_BASE = "/home/amax/ws/EAO/ASPIRE/experiments/eao_contract_eval"

UPLOAD_REL_FILES = [
    "step0_attribution/__init__.py",
    "step0_attribution/core/__init__.py",
    "step0_attribution/core/png_io.py",
    "step0_attribution/core/loader.py",
    "step0_attribution/core/stage_binder.py",
    "step0_attribution/core/contracts.py",
    "step0_attribution/core/attributor.py",
    "step1_real_eval/__init__.py",
    "step1_real_eval/core/__init__.py",
    "step1_real_eval/core/stage_features.py",
    "step1_real_eval/core/llm_backends.py",
    "step1_real_eval/core/zero_shot_contracts.py",
    "step1_real_eval/core/vanilla_llm_baseline.py",
    "step1_real_eval/core/causal_attributor_v1.py",
    "step1_real_eval/remote_campaign_manifest.py",
    "step1_real_eval/run_step1_eval.py",
    "step1_real_eval/online_repair_harness.py",
]


def build_bundle_tarball() -> Path:
    dist_dir = ROOT / "dist"
    dist_dir.mkdir(parents=True, exist_ok=True)
    tar_path = dist_dir / "eao_step1_bundle.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        for rel in UPLOAD_REL_FILES:
            src = WORKSPACE / rel
            tf.add(str(src), arcname=rel)
    return tar_path


def _run_via_openssh(
    host: str,
    user: str,
    password: str,
    tar_path: Path,
    remote_script: str,
) -> int:
    """Fallback SSH/SCP runner using Windows native OpenSSH + askpass helper."""
    env = os.environ.copy()
    askpass_exe = WORKSPACE / "askpass.exe"
    tmp_bat: Path | None = None
    if askpass_exe.is_file():
        env["SSH_ASKPASS"] = str(askpass_exe)
    else:
        with tempfile.NamedTemporaryFile("w", suffix=".bat", delete=False, encoding="ascii") as bf:
            bf.write("@echo off\r\necho %ASPIRE_SSH_PASSWORD%\r\n")
            tmp_bat = Path(bf.name)
        env["SSH_ASKPASS"] = str(tmp_bat)
    env["ASPIRE_SSH_PASSWORD"] = password
    env["SSH_ASKPASS_REQUIRE"] = "force"
    env["DISPLAY"] = "1"

    ssh_opts = ["-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=20"]
    target = f"{user}@{host}"
    try:
        # 1. Create remote dir & unpack tar stream over stdin
        unpack_cmd = f"mkdir -p {REMOTE_BASE} && tar -xzf - -C {REMOTE_BASE}"
        with tar_path.open("rb") as f_in:
            r1 = subprocess.run(
                ["ssh.exe", *ssh_opts, target, unpack_cmd],
                stdin=f_in,
                env=env,
                check=False,
            )
        if r1.returncode != 0:
            return r1.returncode
        print(f"[OpenSSH Upload OK] {tar_path.name} -> {REMOTE_BASE}", flush=True)

        # 2. Execute Step 1 evaluation script
        r2 = subprocess.run(
            ["ssh.exe", *ssh_opts, target, "bash -s"],
            input=remote_script.encode("utf-8"),
            env=env,
            check=False,
        )
        if r2.returncode != 0:
            return r2.returncode

        # 3. SCP back results
        local_results = ROOT / "results"
        local_results.mkdir(parents=True, exist_ok=True)
        for fname in ("step1_comparison_live.json", "step1_report_live.md"):
            subprocess.run(
                [
                    "scp.exe",
                    *ssh_opts,
                    f"{target}:{REMOTE_BASE}/step1_real_eval/results/{fname}",
                    str(local_results / fname),
                ],
                env=env,
                check=False,
            )
        return 0
    finally:
        if tmp_bat is not None:
            tmp_bat.unlink(missing_ok=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="172.130.0.5")
    parser.add_argument("--user", default="amax")
    parser.add_argument("--limit", type=int, default=None)
    parser.add_argument("--pack-only", action="store_true")
    parser.add_argument("--run-online-ab", action="store_true")
    args = parser.parse_args()

    tar_path = build_bundle_tarball()
    print(f"[Bundle Ready] {tar_path} ({tar_path.stat().st_size} bytes)", flush=True)
    if args.pack_only:
        return 0

    password = os.environ.get("ASPIRE_SSH_PASSWORD")
    if not password:
        print("ASPIRE_SSH_PASSWORD is not set; bundle is packaged and ready for live execution.")
        return 2

    limit_arg = f"--limit {args.limit}" if args.limit else ""
    ab_cmd = (
        f"\n.venv-libero/bin/python {REMOTE_BASE}/step1_real_eval/online_repair_harness.py --mode live_ab --backend dsh"
        if args.run_online_ab
        else ""
    )
    remote_script = f"""set -eu
cd /home/amax/ws/EAO/ASPIRE
source deployment/env.sh
.venv-libero/bin/python {REMOTE_BASE}/step1_real_eval/run_step1_eval.py --backend dsh {limit_arg}{ab_cmd}
"""

    try:
        import paramiko  # type: ignore

        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        client.connect(
            args.host,
            username=args.user,
            password=password,
            timeout=20,
            auth_timeout=20,
            look_for_keys=False,
            allow_agent=False,
        )
        client.get_transport().set_keepalive(30)
        try:
            with client.open_sftp() as sftp:
                for rel in UPLOAD_REL_FILES:
                    src = WORKSPACE / rel
                    dst = posixpath.join(REMOTE_BASE, rel)
                    parts = posixpath.dirname(dst).strip("/").split("/")
                    cur = ""
                    for part in parts:
                        cur = f"{cur}/{part}"
                        try:
                            sftp.stat(cur)
                        except IOError:
                            sftp.mkdir(cur)
                    sftp.put(str(src), dst)
            chan = client.get_transport().open_session()
            chan.set_combine_stderr(True)
            chan.exec_command("bash -s")
            chan.sendall(remote_script.encode("utf-8"))
            chan.shutdown_write()
            for chunk in chan.makefile("rb"):
                sys.stdout.buffer.write(chunk)
                sys.stdout.buffer.flush()
            rc = chan.recv_exit_status()
            if rc != 0:
                return rc
            local_results = ROOT / "results"
            local_results.mkdir(parents=True, exist_ok=True)
            with client.open_sftp() as sftp:
                for fname in ("step1_comparison_live.json", "step1_report_live.md"):
                    try:
                        sftp.get(
                            posixpath.join(REMOTE_BASE, f"step1_real_eval/results/{fname}"),
                            str(local_results / fname),
                        )
                    except IOError:
                        pass
            return 0
        finally:
            client.close()
    except ImportError:
        return _run_via_openssh(args.host, args.user, password, tar_path, remote_script)


if __name__ == "__main__":
    raise SystemExit(main())
