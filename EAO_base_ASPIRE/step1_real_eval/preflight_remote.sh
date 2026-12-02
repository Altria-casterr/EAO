set -eu
echo "=== 1. HOST & GPU ==="
hostname
nvidia-smi --query-gpu=index,name,memory.used,memory.free --format=csv,noheader

echo "=== 2. DEPLOYMENT ENV ==="
cat /home/amax/ws/EAO/ASPIRE/deployment/env.sh

echo "=== 3. SERVICES (18114 SAM3 / 18116 PyRoKi) ==="
for p in 18114 18115 18116 18118; do
  code=$(curl -sS -m 3 -o /dev/null -w "%{http_code}" http://127.0.0.1:$p/health 2>/dev/null || echo "DOWN")
  echo "port $p -> $code"
done
pgrep -af '18114|18116|sam3|pyroki|supervise_services' || echo "no provider daemons matched"

echo "=== 4. VERIFY ALL 22 EPISODE RUN_DIRS ==="
/home/amax/ws/EAO/ASPIRE/.venv-libero/bin/python - <<'PY'
from pathlib import Path
SOUP = "/home/amax/ws/EAO/ASPIRE/outputs/runs/2026-11-11_09-35-22_dsh-soup-functional/libero-pro/libero_object_swap/task_0"
DRAWER = "/home/amax/ws/EAO/ASPIRE/outputs/runs/2026-11-11_17-30-56_dsh-drawer-functional/libero-pro/libero_goal_swap/task_0"
paths = [
    f"{SOUP}/debug/initial/0051/run-20261111T015328.551898Z-129a8373",
    f"{SOUP}/debug/initial/0052/run-20261111T015341.432974Z-33c5b94d",
    f"{SOUP}/debug/initial/0053/run-20261111T015354.250803Z-044dd9f5",
    f"{SOUP}/debug/attempts/v01/0051/run-20261111T020102.936800Z-28c2e0d9",
    f"{SOUP}/debug/attempts/v01/0052/run-20261111T020227.599875Z-450c9729",
    f"{SOUP}/debug/attempts/v01/0053/run-20261111T020351.912875Z-f5621f55",
    f"{SOUP}/debug/attempts/v02_frozen_check/0051/run-20261111T023314.448699Z-b6c210dc",
    f"{SOUP}/debug/attempts/v02/0052/run-20261111T022257.375773Z-106f3ca5",
    f"{SOUP}/debug/attempts/v02/0053/run-20261111T022423.861796Z-8557d7d4",
    f"{SOUP}/debug/holdout/0066/run-20261111T023610.866267Z-399285b8",
    f"{SOUP}/debug/holdout/0067/run-20261111T023737.882297Z-909e9760",
    f"{DRAWER}/debug/initial/0051/run-20261111T094307.623545Z-27c61d61",
    f"{DRAWER}/debug/initial/0052/run-20261111T094340.704565Z-a3138b5b",
    f"{DRAWER}/debug/initial/0053/run-20261111T094414.471311Z-bac0c4a8",
    f"{DRAWER}/debug/attempts/v01/0051/run-20261111T100311.949633Z-15e3a3f0",
    f"{DRAWER}/debug/attempts/v01/0052/run-20261111T100537.857159Z-f517db9b",
    f"{DRAWER}/debug/attempts/v01/0053/run-20261111T100732.924274Z-622a43e6",
    f"{DRAWER}/debug/attempts/v02/0051/run-20261111T102211.966827Z-e0cc9813",
    f"{DRAWER}/debug/attempts/v02/0052/run-20261111T102417.749306Z-3090211a",
    f"{DRAWER}/debug/attempts/v02/0053/run-20261111T102622.529584Z-d043cbfe",
    f"{DRAWER}/debug/holdout/0066/run-20261111T103935.010762Z-951c111b",
    f"{DRAWER}/debug/holdout/0067/run-20261111T104138.064619Z-4c9da1dc",
]
ok = sum(1 for p in paths if (Path(p) / "outcome.json").is_file())
missing = [p for p in paths if not (Path(p) / "outcome.json").is_file()]
print(f"RUN_DIRS_FOUND: {ok}/{len(paths)}")
for m in missing:
    print("MISSING:", m)
PY

echo "=== 5. DSH SMOKE PING ==="
t0=$(date +%s)
/home/amax/.npm-global/bin/dsh --profile headless '严禁调用任何工具或读取任何文件，直接输出严格JSON：{"ping":"ok"}' | tail -n 15
t1=$(date +%s)
echo "DSH_ELAPSED_SEC: $((t1 - t0))"
