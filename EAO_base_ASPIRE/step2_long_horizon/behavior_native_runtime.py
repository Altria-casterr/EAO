"""Process-local full-task adapter. Installed ASPIRE sources stay unchanged."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from behavior_native_goal import NativeBehaviorGoalWitness
from cap_harness.behavior import registry
from cap_harness.validation.evaluators import behavior_pickup

native_registry_init = registry.BehaviorTaskRegistry.__init__
FULL_TASKS = tuple(
    replace(task, language='turn on the radio')
    if task.task_name == 'turning_on_radio' else task
    for task in registry.BEHAVIOR_TASKS
)


def registry_init(self, tasks=None):
    native_registry_init(self, FULL_TASKS if tasks is None else tasks)


registry.BehaviorTaskRegistry.__init__ = registry_init
# run.py imports this factory only after adapter.reset. Both methods use the
# same host-only native witness, not the installed pickup/lift proxy.
behavior_pickup.BehaviorPickupWitness = NativeBehaviorGoalWitness

# Reuse only the existing joint-shape and body-motion recording compatibility.
# Importing as a module does not execute its CLI entry point.
import behavior_runtime_compat
from cap_harness.cli import main

if __name__ == '__main__':
    sys.exit(main())
