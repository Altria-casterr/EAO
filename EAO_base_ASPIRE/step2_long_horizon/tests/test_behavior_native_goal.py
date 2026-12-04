from types import SimpleNamespace
import unittest

from step2_long_horizon.behavior_native_goal import NativeBehaviorGoalWitness


class NativeGoalTests(unittest.TestCase):
    def make_env(self, initial=False):
        task = SimpleNamespace(success=False, _evaluate_predicate=lambda *args: None,
            compiled_task=SimpleNamespace(check_goal=lambda fn: (initial, {})))
        return SimpleNamespace(task=task)

    def test_pickup_does_not_succeed_but_native_goal_does(self):
        env = self.make_env()
        witness = NativeBehaviorGoalWitness('turning_on_radio', env)
        # The old proxy would pass a held/lifted radio; only native success counts.
        witness.after_step(SimpleNamespace(held=True, lifted=True), SimpleNamespace(ok=True))
        self.assertFalse(witness.success)
        env.task.success = True
        witness.after_step(None, SimpleNamespace(ok=True))
        self.assertTrue(witness.success)
        self.assertEqual(witness.success_step, 2)
        self.assertFalse(witness.evidence()['rule']['pickup_witness_enabled'])

    def test_already_solved_instance_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'already true'):
            NativeBehaviorGoalWitness('turning_on_radio', self.make_env(initial=True))

    def test_failed_control_does_not_create_success(self):
        env = self.make_env()
        witness = NativeBehaviorGoalWitness('turning_on_radio', env)
        env.task.success = True
        witness.after_step(None, SimpleNamespace(ok=False))
        self.assertFalse(witness.success)


if __name__ == '__main__':
    unittest.main()
