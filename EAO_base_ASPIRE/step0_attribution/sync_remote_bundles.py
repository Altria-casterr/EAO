"""Pull lightweight ASPIRE run bundles from remote server (172.130.0.5) for Step 0 offline evaluation.

Usage (when ASPIRE_SSH_PASSWORD is set in environment):
    set ASPIRE_SSH_PASSWORD=<your_password>
    E:\\EAO\\ASPIRE\\.venv\\Scripts\\python.exe E:\\EAO\\step0_attribution\\sync_remote_bundles.py
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import posixpath
import stat
import sys

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
sys.path.insert(0, str(WORKSPACE / ".deploy-tools"))


KEEP_PREFIXES = (
    "run.json",
    "outcome.json",
    "source/",
    "trace/events.jsonl",
    "trace/calls/",
    "episode/steps.jsonl",
    "media/keyframes/",
    "media/overlays/",
)
SKIP_SUFFIXES = (".mp4", ".npy")


def collect_remote_run_dirs() -> list[tuple[str, str]]:
    """Extract (bundle_name, remote_run_dir) pairs from local validation final-summary.json files."""
    pairs: list[tuple[str, str]] = []
    drawer_summary = json.loads(
        (WORKSPACE / "validation-reports/dsh-drawer-20261111/final-summary.json").read_text(
            encoding="utf-8"
        )
    )
    for ver in drawer_summary.get("versions", []):
        vname = ver["version"]
        for seed, info in ver.get("results", {}).items():
            pairs.append((f"remote_drawer_{vname}_seed{seed}", info["run_dir"]))

    # Note: dsh-soup v00/v01 paths follow the same convention under soup root
    soup_summary = json.loads(
        (WORKSPACE / "validation-reports/dsh-soup-20261111/final-summary.json").read_text(
            encoding="utf-8"
        )
    )
    for trial in soup_summary.get("development_same_source_gate", {}).get("trials", []):
        pairs.append((f"remote_soup_v02_seed{trial['seed']}", trial["run_dir"]))
    return pairs


def should_keep(rel_posix: str) -> bool:
    if any(rel_posix.endswith(ext) for ext in SKIP_SUFFIXES):
        return False
    return any(rel_posix == p or rel_posix.startswith(p) for p in KEEP_PREFIXES)


def download_tree(sftp, remote_dir: str, local_dir: Path, rel: str = "") -> int:
    count = 0
    cur_remote = posixpath.join(remote_dir, rel) if rel else remote_dir
    for entry in sftp.listdir_attr(cur_remote):
        child_rel = posixpath.join(rel, entry.filename) if rel else entry.filename
        if stat.S_ISDIR(entry.st_mode):
            if any(
                child_rel.startswith(p.rstrip("/")) or p.startswith(child_rel + "/")
                for p in KEEP_PREFIXES
            ):
                count += download_tree(sftp, remote_dir, local_dir, child_rel)
        elif should_keep(child_rel):
            dst = local_dir / Path(child_rel)
            dst.parent.mkdir(parents=True, exist_ok=True)
            sftp.get(posixpath.join(remote_dir, child_rel), str(dst))
            count += 1
    return count


def main() -> int:
    password = os.environ.get("ASPIRE_SSH_PASSWORD")
    if not password:
        print("ASPIRE_SSH_PASSWORD is not set; skipping remote SFTP pull.")
        print("Using local cap_harness-recorded golden dataset under data/golden_runs/.")
        return 0

    import paramiko

    out_base = ROOT / "data" / "remote_runs"
    out_base.mkdir(parents=True, exist_ok=True)

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        "172.130.0.5",
        username="amax",
        password=password,
        timeout=20,
        auth_timeout=20,
        look_for_keys=False,
        allow_agent=False,
    )
    try:
        with client.open_sftp() as sftp:
            for name, remote_path in collect_remote_run_dirs():
                target = out_base / name
                files = download_tree(sftp, remote_path, target)
                print(f"[OK] {name}: {files} files -> {target}")
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
