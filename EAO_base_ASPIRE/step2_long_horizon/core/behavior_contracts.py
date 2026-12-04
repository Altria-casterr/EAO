"""BEHAVIOR telemetry adapter for the existing dual-contract attribution engine.

Changes are process-local. Original run artifacts and ASPIRE installations remain intact.
"""
from __future__ import annotations

from pathlib import Path
import numpy as np

from step0_attribution.core import loader
from step0_attribution.core import stage_binder
from step1_real_eval.core import stage_features
from step2_long_horizon.core import calibrated_contracts, long_causal_attributor
from step2_long_horizon.core import long_stage_binder
from step2_long_horizon.core.long_causal_attributor import QuantitativeCausalAttributor

ORIGINAL_LOADER = loader.load_aspire_run
BODY_MOTIONS = {'navigate_to_pose', 'move_torso', 'reset_torso'}
MOTIONS = set(loader.MOTION_TOOL_NAMES) | BODY_MOTIONS


def arm_slice_stats(steps, start, end, arm):
    """Project a public step window to its commanded arm before extracting metrics."""
    prior = [s for s in steps if int(s.get('step_index', -1)) <= start]
    window = ([prior[-1]] if prior else []) + [s for s in steps if start < int(s.get('step_index', -1)) <= end]
    projected = []
    for row in window:
        rs = row.get('robot_state') or {}
        grips = rs.get('gripper_positions') or {}
        poses = rs.get('end_effector_poses') or {}
        if arm not in grips or arm not in poses:
            continue
        projected.append(dict(row, robot_state=dict(rs, gripper_positions={arm: grips[arm]},
            end_effector_poses={arm: poses[arm]})))
    return loader._compute_step_slice(projected, start, end)


def load_behavior_run(path):
    run = ORIGINAL_LOADER(path)
    cursor = 0
    frames = [k for k in run.keyframes if k.label != 'reset']
    held_arm = None
    for call in run.top_calls:
        recorded_name = call.name
        call.name = recorded_name.rsplit('.', 1)[-1]
        inputs = call.inputs if isinstance(call.inputs, dict) else {}
        kwargs = inputs.get('kwargs') or {}
        explicit = kwargs.get('arm')
        arm = explicit if explicit in ('primary', 'secondary') else held_arm or 'primary'
        call.behavior_arm = arm
        if call.name == 'close_gripper' and call.ok:
            held_arm = arm
        if call.name == 'open_gripper' and arm == held_arm:
            held_arm = None
        if call.name not in MOTIONS:
            continue
        before_label = 'before-' + recorded_name
        after_label = 'after-' + recorded_name
        before = next((i for i in range(cursor, len(frames)) if frames[i].label == before_label), None)
        after = next((i for i in range((before + 1) if before is not None else cursor, len(frames))
                      if frames[i].label == after_label), None)
        if before is not None and after is not None:
            call.before_keyframe, call.after_keyframe = frames[before], frames[after]
            cursor = after + 1
            call.step_slice = arm_slice_stats(run.steps, frames[before].step_index, frames[after].step_index, arm)
        if call.name == 'move_to_pose' and call.requested_position is not None:
            output = call.outputs if isinstance(call.outputs, dict) else {}
            observation = output.get('final_observation') or {}
            state = observation.get('robot_state') or {}
            pose = (state.get('end_effector_poses') or {}).get(arm) or {}
            actual = loader._extract_array_list(pose.get('position'))
            if actual is None and call.step_slice is not None:
                actual = call.step_slice.eef_end
            if actual is not None:
                call.final_position_error_m = round(float(np.linalg.norm(np.asarray(actual)-call.requested_position)), 5)
    return run


VOCAB = """BEHAVIOR R1 Pro public StageMetrics (numbers may be None when unobserved):
reached, downstream_reached, calls_total, active_calls_total, active_fail_calls,
seg_calls, seg_nonempty_calls, seg_masks_total, seg_top_score, pc_calls, pc_nonempty_calls,
motion_calls, motion_ok_calls, last_motion_ok, last_pos_err_m, last_tol_m,
pos_err_to_tol_ratio, max_pos_err_m, close_calls, open_calls, post_close_jaw,
closed_move_count, closed_move_final_jaw, closed_move_max_jaw_drop,
closed_move_eef_travel_m, stage_total_eef_disp_m, logged_target_stroke_m,
empty_jaw_stop, jaw_width_above_empty_stop, grip_clearance_above_floor,
episode_terminated_early.

This is a MOBILE, DUAL-ARM R1 Pro manipulation task, not a fixed-tabletop Panda/LIBERO scene.
Motion names include navigate_to_pose, move_torso, reset_torso. Metrics follow the commanded
arm or the carried-object arm, not an unconditional choice of the left arm. Odom is fixed at reset.
Initial S1_perceive before mobile search/navigation (`navigate_to_pose`) is an initial FOV scout:
the target may lie behind the robot at reset and only become visible during S2_approach rotation.
Never require the target to already be visible in frame 0 if `downstream_reached == 1` leads into
mobile search. Conversely, post-navigation perception must localize the target consistently.
empty_jaw_stop is measured from this campaign's empty-space closes, in normalized aperture
units. It is NOT a distance in metres and is NOT the Panda constant 0.024 or 0.085.
Gripper aperture is only supporting evidence: it cannot establish object identity, retention,
or switch/button actuation (clamping a wide side bezel/knob at ~0.35 aperture does not toggle
a front-face button). Never make aperture alone a decisive physical completion predicate.
Use before/after images and overlays for target/part identity, approach face alignment, and
observable state change where visible. Do not copy hidden evaluator thresholds or dimensions.

Emit a goal, precondition, 1-2 completion predicates and 1-2 readiness predicates per stage.
Completion: did this stage achieve its own observable semantic goal?
Readiness: is its physical state suitable for the next stage? A downstream call being reached
only establishes control flow, not a valid grasp or a clear approach corridor.
For motion residuals use the requested tolerance (pos_err_to_tol_ratio), not a transplanted
Panda residual constant. Return UNOBSERVABLE when a required metric or view is missing.
Attach up to three visual questions to important physical subgoals, using stage_before_after
or first_last frames; distinguish target identity, subgoal progress and visibility.
For navigation, base/torso motion is not evidence that the target object itself moved.
episode_terminated_early only exempts post-goal cleanup after a public task_succeeded terminal event.
Do not require every later cleanup stage to run after the task terminates successfully.
Only use the listed numeric metrics in metric_expr / warn_expr; no simulator internals.
"""


class BehaviorAttributor(QuantitativeCausalAttributor):
    def __init__(self, backend, calibration):
        self.calibration = calibration
        self.thresholds = {arm: float(row['empty_threshold']) for arm, row in calibration['arms'].items()}
        for module in [stage_binder, long_stage_binder, stage_features]:
            module.MOTION_APIS = frozenset(set(module.MOTION_APIS) | BODY_MOTIONS)
            if hasattr(module, 'ACTION_OR_PERCEPTION_APIS'):
                module.ACTION_OR_PERCEPTION_APIS = frozenset(set(module.ACTION_OR_PERCEPTION_APIS) | BODY_MOTIONS)
        # Only this campaign's controller process sees these adapter bindings.
        stage_features._infer_empty_jaw_floor = lambda run: min(self.thresholds.values())
        long_causal_attributor.load_aspire_run = load_behavior_run
        long_causal_attributor.enrich_long_horizon_features = self.enrich
        calibrated_contracts.LONG_HORIZON_VOCAB_DOC = VOCAB
        original_aggregate = calibrated_contracts._aggregate_4state
        if not getattr(original_aggregate, 'behavior_empty_safe', False):
            def aggregate(predicates):
                return original_aggregate(predicates) if predicates else 'UNOBSERVABLE'
            aggregate.behavior_empty_safe = True
            calibrated_contracts._aggregate_4state = aggregate
        super().__init__(backend)

    def enrich(self, run, stages):
        bundles = stage_features.extract_all_stage_features(run, stages)
        successful_terminal = run.outcome.get('termination_reason') == 'task_succeeded'
        for st in stages:
            bundle = bundles[st.stage_id]
            calls = [run.top_calls[i] for i in st.matched_call_indices]
            gripped = [c for c in calls if c.name == 'close_gripper']
            arm = getattr((gripped[-1] if gripped else calls[-1]), 'behavior_arm', 'primary') if calls else 'primary'
            threshold = self.thresholds[arm]
            metrics = bundle.metrics
            metrics['empty_jaw_stop'] = threshold
            metrics['empty_jaw_floor'] = threshold
            jaw = metrics.get('post_close_jaw')
            margin = float(jaw)-threshold if isinstance(jaw, (int, float)) else None
            metrics['jaw_width_above_empty_stop'] = margin
            metrics['grip_clearance_above_floor'] = margin
            metrics['episode_terminated_early'] = int(successful_terminal)
            metrics['stage_total_eef_disp_m'] = round(sum(c.step_slice.eef_displacement_m
                for c in calls if c.step_slice is not None and c.name in MOTIONS), 5)
        return bundles

    def summarize(self, *, version_name, seed_run_dirs, prev_passing_seeds=None):
        result = super().summarize_15seed_sweep(version_name=version_name,
            seed_run_dirs=seed_run_dirs, prev_passing_seeds=prev_passing_seeds)
        n = len(seed_run_dirs)
        result['brief_text'] = result['brief_text'].replace('15-SEED', f'{n}-SEED').replace('15/15', f'{n}/{n}')
        result['behavior_adaptation'] = dict(commanded_arm_metrics=True,
            measured_empty_jaw_thresholds=self.thresholds, panda_thresholds_used=False,
            public_task_terminal_exemption_only=True, development_seed_count=n)
        return result
