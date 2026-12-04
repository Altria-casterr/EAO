"""Regression checks for BEHAVIOR R1 Pro telemetry, stage alignment, visuals, and attribution."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from step0_attribution.core.loader import AlignedCall, KeyframeRef, LoadedRun, OverlayRef, StepSliceStats
from step0_attribution.core.stage_binder import PlannedStage
from step1_real_eval.core.llm_backends import LLMBackend
from step1_real_eval.core.stage_features import _pick_camera_png, extract_all_stage_features
from step2_long_horizon.core.behavior_contracts import BehaviorAttributor, arm_slice_stats, load_behavior_run


def steps():
    return [dict(step_index=i, robot_state=dict(
        gripper_positions={'primary': 0.0, 'secondary': 0.8 - 0.1 * i},
        end_effector_poses={'primary': {'position': [0, 0, 0]},
            'secondary': {'position': [0, 0, 0.1 * i]}})) for i in range(4)]


def call(name, arm=None, order=0, outputs=None, overlays=None, terminated=False):
    return AlignedCall(
        call_order=order,
        span_id=f'span-{order}',
        name=name,
        ok=True,
        duration_s=0.1,
        call_dir=None,
        inputs={'kwargs': {'arm': arm} if arm else {}},
        outputs=outputs or {},
        error_code=None,
        error_message=None,
        terminated_flag=terminated,
        overlays=list(overlays or []),
    )


class MockContractBackend(LLMBackend):
    backend_name = 'mock-behavior'

    def __init__(self, contract_spec=None, vqa_reply=None):
        self.contract_spec = contract_spec or {}
        self.vqa_reply = vqa_reply or {
            'target_identity_match': 0.0,
            'subgoal_progress': 0.0,
            'occlusion_visibility': 0.5,
            'evidence': 'target behind robot at reset',
        }
        self.last_vqa_images = []

    def complete_json(self, *, role_tag, system_prompt, user_prompt, images=None):
        if role_tag.startswith('lh_synth_'):
            return self.contract_spec
        if role_tag.startswith('cal_vqa_'):
            self.last_vqa_images = list(images or [])
            return self.vqa_reply
        return {
            'target_stage_id': 'S5_manipulate',
            'pred_id': 'escape_toggle',
            'metric_expr': 'episode_terminated_early == 1',
            'rationale': 'clamped side knob without toggling front button',
        }


CALIBRATION = {
    'arms': {
        'primary': {'empty_threshold': 0.001},
        'secondary': {'empty_threshold': 0.001},
    }
}


def make_stage(sid, idx, phase, spans, apis, matched=None, state='NOT_REACHED'):
    return PlannedStage(
        stage_id=sid,
        index=idx,
        phase=phase,
        line_spans=spans,
        expected_apis=apis,
        tag_hints=[],
        matched_call_indices=list(matched or []),
        execution_state=state,
    )


class BehaviorTelemetryTests(unittest.TestCase):
    def test_right_arm_hold_is_not_replaced_with_left_empty_jaw(self):
        right = arm_slice_stats(steps(), 0, 3, 'secondary')
        left = arm_slice_stats(steps(), 0, 3, 'primary')
        self.assertAlmostEqual(right.jaw_end, 0.5)
        self.assertAlmostEqual(right.eef_displacement_m, 0.3)
        self.assertEqual(left.jaw_end, 0.0)
        self.assertEqual(left.eef_displacement_m, 0.0)

    def test_navigation_uses_held_arm_and_matching_namespaced_frames(self):
        close = call('close_gripper', 'secondary', order=0)
        navigation = call('behavior.navigate_to_pose', order=1)
        run = SimpleNamespace(top_calls=[close, navigation], steps=steps(), keyframes=[
            KeyframeRef('before-behavior.navigate_to_pose', 0, {}),
            KeyframeRef('after-behavior.navigate_to_pose', 3, {})])
        with patch('step2_long_horizon.core.behavior_contracts.ORIGINAL_LOADER', return_value=run):
            loaded = load_behavior_run('synthetic-fixture')
        body = loaded.top_calls[1]
        self.assertEqual(body.name, 'navigate_to_pose')
        self.assertEqual(body.behavior_arm, 'secondary')
        self.assertAlmostEqual(body.step_slice.jaw_end, 0.5)
        self.assertAlmostEqual(body.step_slice.eef_displacement_m, 0.3)

    def test_mobile_search_approach_does_not_swallow_post_navigation_perception(self):
        attributor = BehaviorAttributor(MockContractBackend(), CALIBRATION)
        stages = [
            make_stage('S1_perceive', 0, 'perceive', [(1, 3)], ['segment_text', 'mask_to_point_cloud']),
            make_stage('S2_approach', 1, 'approach', [(4, 10)],
                       ['navigate_to_pose', 'segment_text', 'mask_to_point_cloud']),
            make_stage('S3_perceive_2', 2, 'perceive', [(11, 15)],
                       ['segment_text', 'mask_to_point_cloud', 'solve_ik']),
            make_stage('S4_approach_2', 3, 'approach', [(16, 18)], ['solve_ik', 'move_torso']),
            make_stage('S5_approach_3', 4, 'approach', [(19, 21)], ['move_to_pose']),
            make_stage('S6_acquire', 5, 'acquire', [(22, 23)], ['close_gripper']),
        ]
        seg_out = {'ok': True, 'segmentations': [{'score': 0.85}]}
        pc_out = {'point_count': 120}
        top_calls = [
            call('segment_text', order=0, outputs={'ok': True, 'segmentations': []}),
            # Search turn 1 inside S2_approach
            call('navigate_to_pose', order=1),
            call('segment_text', order=2, outputs=seg_out),
            call('mask_to_point_cloud', order=3, outputs=pc_out),
            # Standoff navigation finishing S2_approach
            call('navigate_to_pose', order=4),
            # Post-navigation perception belonging to S3_perceive_2
            call('segment_text', order=5, outputs=seg_out),
            call('mask_to_point_cloud', order=6, outputs=pc_out),
            call('solve_ik', order=7),
            # Bypassed optional S4_approach_2 (move_torso not called) -> directly S5_approach_3
            call('move_to_pose', order=8),
            call('close_gripper', order=9),
        ]
        attributor.binder.align_calls_to_stages(stages, top_calls)
        self.assertEqual([top_calls[i].call_order for i in stages[1].matched_call_indices], [1, 2, 3, 4])
        self.assertEqual([top_calls[i].call_order for i in stages[2].matched_call_indices], [5, 6, 7])
        self.assertEqual(stages[3].execution_state, 'NOT_REACHED')
        self.assertEqual([top_calls[i].call_order for i in stages[4].matched_call_indices], [8])
        self.assertEqual([top_calls[i].call_order for i in stages[5].matched_call_indices], [9])

    def test_head_camera_preferred_and_perceive_uses_overlay_instead_of_episode_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('rw_first.png', 'head_first.png', 'rw_last.png', 'head_last.png', 'sam3_s3.png', 'nav_after.png'):
                (root / name).write_bytes(b'png')
            kf_first = KeyframeRef('reset', 0, {'right_wrist': root / 'rw_first.png', 'head': root / 'head_first.png'})
            kf_nav = KeyframeRef('after-navigate_to_pose', 50, {'right_wrist': root / 'rw_first.png', 'head': root / 'nav_after.png'})
            kf_last = KeyframeRef('after-go_home', 5000, {'right_wrist': root / 'rw_last.png', 'head': root / 'head_last.png'})
            self.assertEqual(_pick_camera_png(kf_first.camera_pngs), root / 'head_first.png')

            ov = OverlayRef(root / 'sam3_s3.png', root / 'sam3_s3.json', [{'score': 0.9}])
            nav_call = call('navigate_to_pose', order=0)
            nav_call.before_keyframe = kf_first
            nav_call.after_keyframe = kf_nav
            seg_call = call('segment_text', order=1, outputs={'ok': True, 'segmentations': [{'score': 0.9}]}, overlays=[ov])
            stages = [
                make_stage('S1_approach', 0, 'approach', [(1, 2)], ['navigate_to_pose'], matched=[0], state='EXECUTED'),
                make_stage('S2_perceive', 1, 'perceive', [(3, 4)], ['segment_text'], matched=[1], state='EXECUTED'),
            ]
            run = LoadedRun(
                run_dir=root,
                run_meta={'max_steps': 6000},
                outcome={'steps_executed': 5000, 'task_success': False},
                program_source='x = 1\n' * 5,
                program_result={},
                top_calls=[nav_call, seg_call],
                keyframes=[kf_first, kf_nav, kf_last],
                overlays=[ov],
                steps=[],
            )
            bundles = extract_all_stage_features(run, stages)
            vis = bundles['S2_perceive'].visuals
            self.assertEqual(vis.stage_before_png, root / 'nav_after.png')
            self.assertEqual(vis.stage_after_png, root / 'sam3_s3.png')
            self.assertNotEqual(vis.stage_after_png, root / 'head_last.png')

    def test_mobile_scout_and_post_success_fallback_stages_are_exempt(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            p0 = root / 'head0.png'
            p1 = root / 'head1.png'
            p0.write_bytes(b'png')
            p1.write_bytes(b'png')
            spec = {
                'stages': [
                    {
                        'stage_id': 'S1_perceive',
                        'goal': 'initial scout',
                        'precondition': 'reset',
                        'predicates': [
                            {'pred_id': 'p1_seg', 'contract_kind': 'completion', 'decisive': True,
                             'metric_expr': 'seg_nonempty_calls >= 1'},
                            {'pred_id': 'p1_vlm', 'contract_kind': 'completion', 'decisive': True,
                             'vlm_question': 'Is the radio visible?', 'keyframe_pair': 'first_last'},
                        ],
                    },
                    {
                        'stage_id': 'S3_perceive_2',
                        'goal': 'post-nav localize',
                        'precondition': 'arrived',
                        'predicates': [
                            {'pred_id': 'p3_pc', 'contract_kind': 'completion', 'decisive': True,
                             'metric_expr': 'pc_nonempty_calls >= 1'},
                        ],
                    },
                ]
            }
            backend = MockContractBackend(contract_spec=spec)
            attributor = BehaviorAttributor(backend, CALIBRATION)
            code = (
                's0 = segment_text("red radio", "head")\n'
                'nav = navigate_to_pose(0.5, -0.8, 0.7)\n'
                's1 = segment_text("red radio", "head")\n'
                'pc = mask_to_point_cloud(s1, "head")\n'
                'm1 = move_to_pose(pose1, arm="secondary")\n'
                'c1 = close_gripper(arm="secondary")\n'
                'm2 = move_to_pose(pose2, arm="secondary")\n'
                's2 = segment_text("red radio", "head")\n'
                'm3 = move_to_pose(pose3, arm="secondary")\n'
                'c2 = close_gripper(arm="secondary")\n'
            )
            c_close = call('close_gripper', 'secondary', order=5, terminated=True)
            c_close.step_slice = StepSliceStats(10, 20, 10, 1.0, 0.0, 0.0, 1.0, 1.0, [0, 0, 0], [0, 0, 0], 0.0)
            passing_run = LoadedRun(
                run_dir=root,
                run_meta={'max_steps': 6000},
                outcome={'program_ok': True, 'task_success': True, 'steps_executed': 560, 'termination_reason': 'task_succeeded'},
                program_source=code,
                program_result={'language': 'turn on the radio'},
                top_calls=[
                    call('segment_text', order=0, outputs={'ok': True, 'segmentations': []}),
                    call('navigate_to_pose', order=1),
                    call('segment_text', order=2, outputs={'ok': True, 'segmentations': [{'score': 0.9}]}),
                    call('mask_to_point_cloud', order=3, outputs={'point_count': 80}),
                    call('move_to_pose', 'secondary', order=4),
                    c_close,
                ],
                keyframes=[KeyframeRef('reset', 0, {'head': p0}), KeyframeRef('after-close_gripper', 20, {'head': p1})],
                overlays=[],
                steps=[],
            )
            rep = attributor.diagnose_episode(passing_run, dev_task_success=True, enable_vlm=True)
            self.assertFalse(rep.has_fault)
            self.assertFalse(rep.is_fragile_pass)
            self.assertLess(rep.max_stage_deviation, 0.35)


if __name__ == '__main__':
    unittest.main()
