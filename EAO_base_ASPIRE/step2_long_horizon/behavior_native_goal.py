"""Host-only BEHAVIOR PredicateGoal witness; never exposed to policy agents.

Reads the simulator's own task.success after each real environment step. It does
not implement a replacement task predicate or mutate any simulator state.
"""
from __future__ import annotations


class NativeBehaviorGoalWitness:
    def __init__(self, task_name, native_env, *, target_scope=None):
        if task_name != 'turning_on_radio':
            raise ValueError('This campaign is restricted to turning_on_radio')
        self.task_name = task_name
        self._task = native_env.task
        initial, status = self._task.compiled_task.check_goal(self._task._evaluate_predicate)
        if initial:
            raise RuntimeError('Invalid evaluation instance: native BDDL goal already true at reset')
        self.initial_goal_status = status
        self._success = False
        self._success_step = None
        self._steps = 0
        self._last_native_success = False

    @property
    def success(self):
        return self._success

    @property
    def success_step(self):
        return self._success_step

    def after_step(self, action, result):
        if not result.ok:
            return
        self._steps += 1
        # BaseTask.step computes this from native termination conditions, including
        # PredicateGoal -> compiled_task.check_goal(_evaluate_predicate).
        native_success = bool(self._task.success)
        self._last_native_success = native_success
        if native_success and not self._success:
            self._success = True
            self._success_step = self._steps

    def evidence(self, *, final_native_success=None):
        return {
            'schema_version': 1,
            'task_name': self.task_name,
            'rule': {'source': 'OmniGibson BaseTask.success / native BDDL PredicateGoal',
                     'pickup_witness_enabled': False,
                     'state_mutation_by_evaluator': False},
            'initial_goal_satisfied': False,
            'checks': {'native_bddl_goal': self._success},
            'success_step': self._success_step,
            'steps_observed': self._steps,
            'last_native_task_success': self._last_native_success,
            'final_native_success': self._last_native_success,
            'protocol_success': self._success,
        }
