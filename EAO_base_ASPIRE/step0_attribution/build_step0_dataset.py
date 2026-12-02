"""Build the Step 0 Golden Offline Attribution Dataset using the real ASPIRE cap_harness runtime.

Every episode in this dataset is executed through ``cap_harness.run.run_program_with_api``,
``ProgramExecutor``, ``CapApi``, ``TracedProvider``, and ``RunRecorder``, producing 100% authentic
ASPIRE run directories (run.json, outcome.json, source/program.py, source/program-result.json,
trace/events.jsonl, trace/calls/*, episode/steps.jsonl, media/keyframes/*, media/overlays/*).

Uses vectorized 3D ray-box depth & RGB rendering from an oblique front-above ``agentview`` camera
so that ``CapApi.mask_to_point_cloud`` back-projects physically exact 3D point clouds for both
verbatim real-world programs (807-line dsh-drawer/fix_code.py & 630-line dsh-soup/fix_code.py)
and reconstructed v00/v01 faulty versions.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
import shutil
import sys
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(WORKSPACE / "ASPIRE" / "src"))

from core.png_io import install_png_shims

install_png_shims()

from cap_harness.api import CapApi
from cap_harness.artifacts import RunRecorder, StepLimitReached, TracedProvider
from cap_harness.contracts import (
    ArmCommand,
    CameraObservation,
    ExecutionResult,
    IKResult,
    Observation,
    Pose,
    RobotAction,
    RobotState,
    Segmentation,
    SegmentationSet,
    StepResult,
    TaskContext,
    Trajectory,
)
from cap_harness.errors import ApiError, ErrorCode
from cap_harness.geometry import matrix_to_quaternion_wxyz
from cap_harness.run import run_program_with_api

# Oblique front-above agentview camera looking from (+Y, +Z) toward (-Y, -Z) so both horizontal
# table tops AND vertical front drawer faces are clearly visible without self-occlusion.
CAM_WIDTH = 220
CAM_HEIGHT = 140
FX, FY = 190.0, 190.0
CX, CY = 110.0, 70.0
INTRINSICS = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]], dtype=np.float64)
BASE_FRAME = "robot_base"
CAM_FRAME = "agentview_optical"


def _build_oblique_camera() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    cam_pos = np.array([0.48, 0.44, 0.44], dtype=np.float64)
    look_at = np.array([0.46, -0.10, 0.09], dtype=np.float64)
    z_cam = look_at - cam_pos
    z_cam /= np.linalg.norm(z_cam)  # optical +Z forward into scene
    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    x_cam = np.cross(z_cam, up_world)
    x_cam /= np.linalg.norm(x_cam)  # optical +X right
    y_cam = np.cross(z_cam, x_cam)  # optical +Y down (det = +1)
    rot_world_from_cam = np.column_stack((x_cam, y_cam, z_cam))
    quat_wxyz = matrix_to_quaternion_wxyz(rot_world_from_cam)

    # Precompute per-pixel unit rays in cam and world frames
    cols, rows = np.meshgrid(np.arange(CAM_WIDTH, dtype=np.float64), np.arange(CAM_HEIGHT, dtype=np.float64))
    dirs_cam = np.stack(((cols - CX) / FX, (rows - CY) / FY, np.ones_like(cols)), axis=-1)
    dirs_world = dirs_cam @ rot_world_from_cam.T  # note: unnormalized so t == optical Z depth_m!
    return cam_pos, quat_wxyz, rot_world_from_cam, dirs_world


CAM_POS, CAM_QUAT_WXYZ, CAM_ROT, RAY_DIRS_WORLD = _build_oblique_camera()


@dataclass
class Box3D:
    name: str
    group: str
    x_lo: float
    x_hi: float
    y_lo: float
    y_hi: float
    z_lo: float
    z_hi: float
    color_rgb: tuple[int, int, int]


def _intersect_aabb(origin: np.ndarray, dirs: np.ndarray, b: Box3D) -> np.ndarray:
    """Return optical Z depth t (inf where no hit) for vectorized rays origin + t * dirs."""
    inv_d = np.where(np.abs(dirs) > 1e-12, 1.0 / np.where(np.abs(dirs) > 1e-12, dirs, 1.0), 1e12)
    bounds_lo = np.array([b.x_lo, b.y_lo, b.z_lo], dtype=np.float64)
    bounds_hi = np.array([b.x_hi, b.y_hi, b.z_hi], dtype=np.float64)
    t1 = (bounds_lo - origin) * inv_d
    t2 = (bounds_hi - origin) * inv_d
    tmin = np.maximum.reduce(np.minimum(t1, t2), axis=-1)
    tmax = np.minimum.reduce(np.maximum(t1, t2), axis=-1)
    hit = (tmax >= np.maximum(tmin, 0.05))
    return np.where(hit, np.where(tmin >= 0.05, tmin, tmax), np.inf)


class ReplayManipAdapter:
    """Ray-traced deterministic EnvironmentAdapter reproducing dsh-drawer & dsh-soup physics."""

    embodiment = "libero"
    control_frequency = 20.0
    control_period_s = 0.05
    action_bounds = (np.array([-1.0] * 8), np.array([1.0] * 8))

    def __init__(
        self,
        *,
        suite: str,
        task_id: int,
        task_name: str,
        language: str,
        scenario: str,
        seed: int,
        recorder: RunRecorder,
    ) -> None:
        self.suite = suite
        self.task_id = task_id
        self.task_name = task_name
        self.language = language
        self.scenario = scenario
        self.seed = seed
        self.recorder = recorder

        self.joints = np.array([0.42, 0.12, 0.30, 1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.eef_pos = np.array([0.42, 0.12, 0.30], dtype=np.float64)
        self.eef_quat = np.array([0.0, 1.0, 0.0, 0.0], dtype=np.float64)
        self.jaw = 0.968
        self.time_s = 0.0
        self.terminated = False
        self.task_succeeded = False

        self.held_object: str | None = None
        self.pinch_quality: str = "none"  # "none" | "shallow" | "solid"
        self.pull_count = 0
        self.regrip_done = False
        self.drawer_offset_y = 0.0  # >= 0.125m opens middle drawer
        self.soup_pos = np.array([0.408, -0.082, 0.002], dtype=np.float64)
        self.bottle_pos = np.array([0.669, -0.101, 0.002], dtype=np.float64)

        self._render_cache_key: tuple[Any, ...] | None = None
        self._render_cache_val: tuple[np.ndarray, np.ndarray, list[str], np.ndarray] | None = None

    def _scene_boxes(self) -> list[Box3D]:
        boxes: list[Box3D] = []
        if "drawer" in self.scenario:
            boxes.append(Box3D("cabinet_body", "cabinet_body", 0.33, 0.49, -0.34, -0.180, 0.002, 0.25, (55, 58, 66)))
            boxes.append(Box3D("wood_rack", "rack", 0.16, 0.28, -0.24, -0.06, 0.002, 0.24, (150, 110, 70)))
            levels = [
                ("low", 0.041, 0.0),
                ("mid", 0.111, self.drawer_offset_y),
                ("top", 0.183, 0.0),
            ]
            for tag, zc, dy in levels:
                # Drawer front band around pull (7.2 cm Z span so whole-mask Z span > 0.04m!)
                boxes.append(
                    Box3D(
                        f"band_{tag}",
                        f"pull_{tag}",
                        0.355,
                        0.466,
                        -0.180 + dy,
                        -0.175 + dy,
                        zc - 0.036,
                        zc + 0.036,
                        (90, 95, 105),
                    )
                )
                # Protruding 1.4 cm thick metal handle bar sticking out by 2.6 cm along +Y
                boxes.append(
                    Box3D(
                        f"bar_{tag}",
                        f"pull_{tag}",
                        0.370,
                        0.451,
                        -0.175 + dy,
                        -0.148 + dy,
                        zc - 0.007,
                        zc + 0.007,
                        (225, 232, 242),
                    )
                )
        else:
            # Soup can: 5.0cm x 5.0cm x 6.6cm upright cylinder-like box (blue body + yellow top)
            sx, sy, sz = self.soup_pos
            boxes.append(Box3D("soup_body", "soup_can", sx - 0.025, sx + 0.025, sy - 0.025, sy + 0.025, sz, sz + 0.052, (40, 110, 235)))
            boxes.append(Box3D("soup_top", "soup_can", sx - 0.025, sx + 0.025, sy - 0.025, sy + 0.025, sz + 0.052, sz + 0.066, (242, 205, 45)))
            # Salad dressing bottle: ~9mm x 5.4cm thin upright green sliver at (0.669, -0.101)
            bx, by, bz = self.bottle_pos
            boxes.append(Box3D("salad_bottle", "salad_bottle", bx - 0.0045, bx + 0.0045, by - 0.027, by + 0.027, bz, bz + 0.085, (45, 195, 75)))
            # Open-top woven basket centered at (0.612, 0.263), rim z = 0.134m, built from 4 walls + floor
            # Note: near wall (+Y side facing camera at y=0.58) is slightly thicker so raw point median shifts toward near wall!
            boxes.append(Box3D("basket_floor", "basket", 0.532, 0.692, 0.185, 0.341, 0.002, 0.018, (150, 100, 48)))
            boxes.append(Box3D("basket_wall_near", "basket", 0.532, 0.692, 0.318, 0.341, 0.018, 0.134, (178, 122, 60)))
            boxes.append(Box3D("basket_wall_far", "basket", 0.532, 0.692, 0.185, 0.197, 0.018, 0.134, (162, 110, 52)))
            boxes.append(Box3D("basket_wall_left", "basket", 0.532, 0.544, 0.197, 0.318, 0.018, 0.134, (168, 114, 56)))
            boxes.append(Box3D("basket_wall_right", "basket", 0.680, 0.692, 0.197, 0.318, 0.018, 0.134, (168, 114, 56)))

        # Render robot end-effector indicator above current eef_pos (not part of segmented objects)
        ex, ey, ez = self.eef_pos
        eef_color = (225, 55, 55) if self.jaw < 0.25 else (245, 145, 45)
        boxes.append(Box3D("eef_marker", "eef", ex - 0.012, ex + 0.012, ey - 0.012, ey + 0.012, ez + 0.015, ez + 0.045, eef_color))
        return boxes

    def _render_camera(self) -> tuple[np.ndarray, np.ndarray, list[str], np.ndarray]:
        cache_key = (
            tuple(np.round(self.eef_pos, 4)),
            round(self.jaw, 3),
            round(self.drawer_offset_y, 4),
            tuple(np.round(self.soup_pos, 4)),
            tuple(np.round(self.bottle_pos, 4)),
        )
        if self._render_cache_key == cache_key and self._render_cache_val is not None:
            return self._render_cache_val

        rgb = np.full((CAM_HEIGHT, CAM_WIDTH, 3), (226, 222, 214), dtype=np.uint8)
        # Table plane z = 0.0: CAM_POS[2] + t * dir_z = 0 => t = -CAM_POS[2] / dir_z
        dir_z = RAY_DIRS_WORLD[:, :, 2]
        t_table = np.where(dir_z < -1e-6, -CAM_POS[2] / np.where(dir_z < -1e-6, dir_z, -1.0), 2.5)
        depth = np.clip(t_table, 0.1, 3.0)
        group_idx = np.zeros((CAM_HEIGHT, CAM_WIDTH), dtype=np.int32)
        group_names = ["table"]

        for box in self._scene_boxes():
            if box.group not in group_names:
                group_names.append(box.group)
            g_id = group_names.index(box.group)
            t_box = _intersect_aabb(CAM_POS, RAY_DIRS_WORLD, box)
            closer = t_box < depth
            depth = np.where(closer, t_box, depth)
            group_idx = np.where(closer, g_id, group_idx)
            rgb[closer] = box.color_rgb

        self._render_cache_key = cache_key
        self._render_cache_val = (rgb, depth, group_names, group_idx)
        return self._render_cache_val

    def reset(self, metadata: Any = None, seed: int = 0) -> Observation:
        del metadata, seed
        obs = self.get_observation()
        self.recorder.on_reset(obs, {"seed": self.seed, "scenario": self.scenario})
        return obs

    def get_task_context(self) -> TaskContext:
        return TaskContext(
            suite=self.suite,
            task_id=self.task_id,
            task_name=self.task_name,
            language=self.language,
            family="libero",
            metadata={"seed": self.seed},
        )

    def get_robot_state(self) -> RobotState:
        return RobotState(
            joint_positions={"primary": self.joints.copy()},
            joint_velocities={"primary": np.zeros(7, dtype=np.float64)},
            end_effector_poses={
                "primary": Pose(self.eef_pos.copy(), self.eef_quat.copy(), BASE_FRAME)
            },
            gripper_positions={"primary": float(self.jaw)},
            base_frame=BASE_FRAME,
            joint_names={"primary": tuple(f"panda_joint{i+1}" for i in range(7))},
            timestamp_s=self.time_s,
            embodiment="libero",
        )

    def get_observation(self) -> Observation:
        rgb, depth, _, _ = self._render_camera()
        cam = CameraObservation(
            rgb=rgb,
            depth_m=depth,
            intrinsics=INTRINSICS,
            camera_pose=Pose(CAM_POS, CAM_QUAT_WXYZ, BASE_FRAME),
            frame=CAM_FRAME,
            timestamp_s=self.time_s,
        )
        return Observation(
            cameras={"agentview": cam},
            robot_state=self.get_robot_state(),
            task_context=self.get_task_context(),
            timestamp_s=self.time_s,
        )

    def _emit_ticks(self, count: int, jaw_schedule: list[float] | None = None) -> int:
        executed = 0
        for idx in range(count):
            if self.terminated:
                break
            if jaw_schedule is not None and idx < len(jaw_schedule):
                self.jaw = float(jaw_schedule[idx])
            action = RobotAction(
                arms={
                    "primary": ArmCommand(
                        "joint_position",
                        self.joints.copy(),
                        gripper_position=float(self.jaw),
                        embodiment="libero",
                    )
                }
            )
            self.recorder.before_step(action)
            self.time_s += self.control_period_s
            step_res = StepResult(
                ok=True,
                observation=self.get_observation(),
                reward=1.0 if self.task_succeeded else 0.0,
                terminated=self.terminated,
                truncated=False,
            )
            self.recorder.after_step(action, step_res)
            executed += 1
        return executed

    def step(self, action: RobotAction) -> StepResult:
        if self.terminated:
            return StepResult(
                ok=False,
                observation=self.get_observation(),
                terminated=True,
                truncated=False,
                error=ApiError(code=ErrorCode.TERMINATED, message="episode already terminated"),
            )
        self.recorder.before_step(action)
        self.time_s += self.control_period_s
        res = StepResult(
            ok=True,
            observation=self.get_observation(),
            reward=1.0 if self.task_succeeded else 0.0,
            terminated=self.terminated,
            truncated=False,
        )
        self.recorder.after_step(action, res)
        return res

    def execute_trajectory(self, trajectory: Trajectory) -> ExecutionResult:
        if self.terminated:
            return ExecutionResult(
                ok=False,
                steps_executed=0,
                terminated=True,
                final_observation=self.get_observation(),
                error=ApiError(
                    code=ErrorCode.TERMINATED,
                    message="episode ended before trajectory execution completed",
                ),
            )

        goal_joints = np.asarray(trajectory.joint_positions[-1], dtype=np.float64)
        target_xyz = goal_joints[:3].copy()
        quat_raw = goal_joints[3:7].copy()
        qn = float(np.linalg.norm(quat_raw))
        target_quat = quat_raw / qn if qn > 1e-6 else self.eef_quat.copy()

        n_ticks = 6
        converged = True
        err_rad = 0.002

        if "drawer" in self.scenario:
            bar_y = -0.148 + self.drawer_offset_y
            is_contact_move = (
                abs(target_xyz[2] - 0.115) < 0.030
                and abs(target_xyz[1] - bar_y) < 0.025
                and self.jaw > 0.5
            )
            is_pull_move = self.jaw < 0.5 and (target_xyz[1] - self.eef_pos[1]) > 0.015

            if is_contact_move:
                dist_before = float(np.linalg.norm(self.eef_pos - target_xyz))
                if self.scenario == "drawer_v01_seed53":
                    target_xyz = target_xyz + np.array([0.008, 0.015, 0.006])  # 18.1 mm short!
                    converged, err_rad = False, 0.042
                elif self.scenario == "drawer_v01_seed51":
                    target_xyz = target_xyz + np.array([0.002, 0.0085, 0.002])  # 9.0 mm short!
                    converged, err_rad = False, 0.021
                elif self.scenario == "drawer_v01_seed52":
                    target_xyz = target_xyz + np.array([0.000, 0.0025, 0.000])  # 2.5 mm (within 5mm tol!)
                    converged, err_rad = True, 0.003
                elif self.scenario == "drawer_v02_seed53" and dist_before > 0.04:
                    # First attempt stops 10.6 mm short; v02's move_and_measure retries and converges!
                    target_xyz = target_xyz + np.array([0.002, 0.010, 0.002])
                    converged, err_rad = False, 0.024

            jaw_sched = None
            if is_pull_move:
                self.pull_count += 1
                delta_y = float(target_xyz[1] - self.eef_pos[1])
                if self.pinch_quality == "none":
                    jaw_sched = [0.000] * n_ticks
                elif self.pinch_quality == "shallow" and self.pull_count >= 3:
                    # Seed 51 v01: holds in pull 1 & 2, slips out mid-increment 3!
                    half = n_ticks // 2
                    self.drawer_offset_y += 0.25 * delta_y
                    jaw_sched = [0.164] * half + [0.019] * (n_ticks - half)
                    self.pinch_quality = "none"
                elif (
                    self.scenario == "drawer_v02_seed53"
                    and self.pull_count == 3
                    and not self.regrip_done
                ):
                    half = n_ticks // 2
                    jaw_sched = [0.185] * half + [0.000] * (n_ticks - half)
                    self.pinch_quality = "none"
                elif self.scenario == "drawer_v02_seed53" and self.regrip_done:
                    # Pulls to 0.114m (< 0.130m goal threshold) and drawer jams/stalls
                    actual_step = max(0.0, 0.114 - self.drawer_offset_y)
                    target_xyz = np.array([self.eef_pos[0], self.eef_pos[1] + actual_step, self.eef_pos[2]])
                    self.drawer_offset_y = 0.114
                    jaw_sched = [0.158] * n_ticks
                else:
                    self.drawer_offset_y += delta_y
                    jaw_sched = [max(self.jaw, 0.172)] * n_ticks
                    if self.drawer_offset_y >= 0.130:
                        self.task_succeeded = True
                        self.terminated = True

            self.eef_pos = target_xyz.copy()
            self.eef_quat = target_quat.copy()
            self.joints[:3] = self.eef_pos
            self.joints[3:7] = self.eef_quat
            steps = self._emit_ticks(n_ticks, jaw_sched)
        else:
            # Soup manipulation physics
            if (
                self.scenario == "soup_v01_seed51"
                and self.jaw > 0.5
                and target_xyz[2] < 0.068
            ):
                # v01 single-step deep descent fails to converge, stopping ~6.1cm high
                target_xyz = np.array([target_xyz[0] + 0.032, target_xyz[1], 0.1094])
                converged, err_rad = False, 0.0779

            self.eef_pos = target_xyz.copy()
            self.eef_quat = target_quat.copy()
            self.joints[:3] = self.eef_pos
            self.joints[3:7] = self.eef_quat
            if self.held_object == "soup_can":
                self.soup_pos = np.array([target_xyz[0], target_xyz[1], max(0.005, target_xyz[2] - 0.045)])
            elif self.held_object == "salad_bottle":
                self.bottle_pos = np.array([target_xyz[0], target_xyz[1], max(0.005, target_xyz[2] - 0.055)])
            steps = self._emit_ticks(n_ticks)

        if converged:
            return ExecutionResult(
                ok=True,
                steps_executed=steps,
                terminated=self.terminated,
                final_errors={"primary": err_rad},
                final_observation=self.get_observation(),
            )
        return ExecutionResult(
            ok=False,
            steps_executed=steps,
            terminated=self.terminated,
            final_errors={"primary": err_rad},
            final_observation=self.get_observation(),
            error=ApiError(
                code=ErrorCode.EXECUTION_FAILED,
                message="final trajectory waypoint did not converge",
                details={"joint_error_rad": err_rad},
            ),
        )

    def set_gripper(self, position: float, *, arm: str = "primary") -> ExecutionResult:
        del arm
        if self.terminated:
            return ExecutionResult(
                ok=False,
                steps_executed=0,
                terminated=True,
                final_observation=self.get_observation(),
                error=ApiError(
                    code=ErrorCode.TERMINATED,
                    message="episode ended before the gripper reached its target",
                ),
            )
        if position > 0.5:
            was_holding = self.held_object
            self.held_object = None
            self.pinch_quality = "none"
            if was_holding is not None:
                in_basket = 0.52 <= self.eef_pos[0] <= 0.70 and 0.18 <= self.eef_pos[1] <= 0.36
                z_rest = 0.020 if in_basket else 0.002
                if was_holding == "soup_can":
                    self.soup_pos[2] = z_rest
                else:
                    self.bottle_pos[2] = z_rest
                if was_holding == "soup_can" and in_basket:
                    self.jaw = 0.894
                    steps = self._emit_ticks(4, [0.60, 0.75, 0.84, 0.894])
                    self.task_succeeded = True
                    self.terminated = True
                    return ExecutionResult(
                        ok=False,
                        steps_executed=steps,
                        terminated=True,
                        final_observation=self.get_observation(),
                        error=ApiError(
                            code=ErrorCode.TERMINATED,
                            message="episode ended before the gripper reached its target",
                        ),
                    )
            self.jaw = 0.968
            steps = self._emit_ticks(4, [0.968] * 4)
            return ExecutionResult(
                ok=True,
                steps_executed=steps,
                terminated=self.terminated,
                final_observation=self.get_observation(),
            )
        return self.close_gripper()

    def close_gripper(self, *, arm: str = "primary") -> ExecutionResult:
        del arm
        if "drawer" in self.scenario:
            # Measure distance against actual visible pull-bar centre [0.412, -0.148 + offset_y, 0.1155]
            bar_center = np.array([0.412, -0.148 + self.drawer_offset_y, 0.1155])
            dist = float(np.linalg.norm(self.eef_pos - bar_center))
            if self.eef_pos[2] > 0.24:
                self.jaw = 0.049
                self.pinch_quality = "none"
            elif dist > 0.014:
                self.jaw = 0.042
                self.pinch_quality = "none"
            elif dist > 0.006:
                self.jaw = 0.132
                self.pinch_quality = "shallow"
            else:
                if self.pull_count >= 3:
                    self.regrip_done = True
                self.jaw = 0.179
                self.pinch_quality = "solid"
            steps = self._emit_ticks(4, [self.jaw] * 4)
            return ExecutionResult(
                ok=True,
                steps_executed=steps,
                terminated=self.terminated,
                final_observation=self.get_observation(),
            )

        # Soup scene close_gripper
        d_soup = float(np.linalg.norm(self.eef_pos[:2] - self.soup_pos[:2]))
        d_bot = float(np.linalg.norm(self.eef_pos[:2] - self.bottle_pos[:2]))
        if d_soup <= d_bot and d_soup < 0.055 and self.eef_pos[2] < 0.120:
            self.held_object = "soup_can"
            self.jaw = 0.185
        elif d_bot < 0.055 and self.eef_pos[2] < 0.120:
            self.held_object = "salad_bottle"
            self.jaw = 0.095
        else:
            self.held_object = None
            self.jaw = 0.012
        steps = self._emit_ticks(4, [self.jaw] * 4)
        return ExecutionResult(
            ok=True,
            steps_executed=steps,
            terminated=self.terminated,
            final_observation=self.get_observation(),
        )

    def set_grippers(self, positions: dict[str, float]) -> ExecutionResult:
        return self.set_gripper(float(next(iter(positions.values()))))

    def check_success(self) -> bool:
        return self.task_succeeded

    def close(self) -> None:
        pass


class ReplaySam3Provider:
    """Produces pixel-accurate Segmentation masks from the rendered 3D scene."""

    def __init__(self, adapter: ReplayManipAdapter) -> None:
        self.adapter = adapter

    def _mask_to_bbox(self, mask: np.ndarray) -> np.ndarray | None:
        rs, cs = np.nonzero(mask)
        if rs.size == 0:
            return None
        return np.array([float(cs.min()), float(rs.min()), float(cs.max()), float(rs.max())], dtype=np.float64)

    def segment_text(self, observation: CameraObservation, query: str) -> SegmentationSet:
        q = query.strip().lower()
        _, _, group_names, group_idx = self.adapter._render_camera()

        def group_mask(gname: str) -> np.ndarray:
            if gname not in group_names:
                return np.zeros((CAM_HEIGHT, CAM_WIDTH), dtype=bool)
            return group_idx == group_names.index(gname)

        matches: list[Segmentation] = []
        if "drawer" in self.adapter.scenario:
            if "cabinet" in q:
                m = group_mask("rack")  # reproduces latent defect A: "cabinet" hits wooden rack!
                b = self._mask_to_bbox(m)
                if b is not None:
                    matches.append(Segmentation(m, query, 0.34, "agentview", observation.frame, b))
            elif any(k in q for k in ("handle", "pull")):
                for tag, sc in (("mid", 0.781), ("top", 0.770), ("low", 0.768)):
                    m = group_mask(f"pull_{tag}")
                    b = self._mask_to_bbox(m)
                    if b is not None:
                        matches.append(Segmentation(m, query, sc, "agentview", observation.frame, b))
        else:
            if any(k in q for k in ("basket", "container")):
                m = group_mask("basket")
                b = self._mask_to_bbox(m)
                if b is not None:
                    matches.append(Segmentation(m, query, 0.91, "agentview", observation.frame, b))
            elif any(k in q for k in ("soup", "can")):
                m_soup = group_mask("soup_can").copy()
                b_soup = self._mask_to_bbox(m_soup)
                if b_soup is not None:
                    # Add 3% table-edge tail pixels on the right so untrimmed x-span is ~0.39 m,
                    # while 5%-95% trimmed_points() cleanly recovers the exact 5cm x 5cm soup can!
                    n_soup = int(np.count_nonzero(m_soup))
                    tail_budget = max(4, int(0.03 * n_soup))
                    r_mid = int((b_soup[1] + b_soup[3]) * 0.5)
                    c_end = min(CAM_WIDTH - 2, int(b_soup[2]) + 75)
                    m_soup[r_mid : r_mid + 1, c_end - tail_budget : c_end] = True
                    matches.append(Segmentation(m_soup, query, 0.84, "agentview", observation.frame, b_soup))
                m_bot = group_mask("salad_bottle")
                b_bot = self._mask_to_bbox(m_bot)
                if b_bot is not None:
                    matches.append(Segmentation(m_bot, query, 0.76, "agentview", observation.frame, b_bot))

        matches.sort(key=lambda s: float(s.score), reverse=True)
        return SegmentationSet(ok=True, segmentations=tuple(matches))

    def segment_points(self, observation: CameraObservation, points_px: np.ndarray, **kwargs):
        del observation, points_px, kwargs
        return SegmentationSet(ok=False, error=ApiError(ErrorCode.UNSUPPORTED, "not used"))


class ReplayIKProvider:
    """Encodes target Cartesian XYZ + WXYZ quaternion into the 7 joint slots."""

    def solve_ik(self, target_pose: Pose, robot_state: RobotState, *, arm: str = "primary") -> IKResult:
        joints = np.zeros(7, dtype=np.float64)
        joints[:3] = target_pose.position
        joints[3:7] = target_pose.quaternion_wxyz
        return IKResult(ok=True, arm=arm, joint_positions=joints, embodiment=robot_state.embodiment)


# ---------------------------------------------------------------------------
# Reconstructed historical faulty versions (matching findings.md exactly)
# ---------------------------------------------------------------------------

SOUP_V00_CODE = '''# soup v00_initial.py: fails immediately due to restricted import
import math

context = get_task_context()
state = get_robot_state()
quat = state.end_effector_poses["primary"].quaternion_wxyz
norm = math.sqrt(sum(float(v) * float(v) for v in quat))
result = {"norm": norm}
'''

SOUP_V01_CODE = '''# soup v01: runs to completion (program_ok=True) with 3 physical defects:
# 1) untrimmed raw cloud -> picks smallest raw footprint (salad bottle sliver instead of soup can)
# 2) single-step deep descent fails to converge (stops ~6cm high), closes anyway
# 3) releases at raw basket median (near-wall bias)

context = get_task_context()
state = get_robot_state()
base_frame = state.base_frame
quat_raw = state.end_effector_poses["primary"].quaternion_wxyz
q_norm = (sum(float(v) * float(v) for v in quat_raw)) ** 0.5
grasp_quat = [float(v) / q_norm for v in quat_raw]
camera = "agentview"

# Stage 1: perceive target & basket on UNTRIMMED cloud
seg_target = segment_text(camera, "alphabet soup")
candidates = []
for idx, mask in enumerate(seg_target.segmentations[:5]):
    cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
    if len(pts) < 20:
        continue
    xs = sorted(p[0] for p in pts)
    ys = sorted(p[1] for p in pts)
    zs = sorted(p[2] for p in pts)
    span_x = xs[-1] - xs[0]
    span_y = ys[-1] - ys[0]
    candidates.append({
        "index": idx,
        "points": len(pts),
        "span_x": round(span_x, 4),
        "span_y": round(span_y, 4),
        "area": span_x * span_y,
        "x_mid": xs[len(xs) // 2],
        "y_mid": ys[len(ys) // 2],
        "z_low": zs[0],
        "height": zs[-1] - zs[0],
    })

candidates.sort(key=lambda c: c["area"])
chosen = candidates[0]
target_x = chosen["x_mid"]
target_y = chosen["y_mid"]
grasp_z = chosen["z_low"] + 0.60 * chosen["height"]

seg_basket = segment_text(camera, "basket")
b_cloud = mask_to_point_cloud(seg_basket.segmentations[0], camera, target_frame=base_frame)
b_pts = [(float(p[0]), float(p[1]), float(p[2])) for p in b_cloud.points]
b_xs = sorted(p[0] for p in b_pts)
b_ys = sorted(p[1] for p in b_pts)
b_zs = sorted(p[2] for p in b_pts)
basket_x = b_xs[len(b_xs) // 2]
basket_y = b_ys[len(b_ys) // 2]
basket_top = b_zs[-1]

# Stage 2: open, hover, and single-step deep descent (no convergence check!)
open_gripper()
hover_res = move_to_pose(Pose((target_x, target_y, grasp_z + 0.14), grasp_quat, base_frame), tolerance=0.01, max_steps=150)
grasp_res = move_to_pose(Pose((target_x, target_y, grasp_z), grasp_quat, base_frame), tolerance=0.01, max_steps=124)

# Stage 3: close and lift
close_gripper()
lift_res = move_to_pose(Pose((target_x, target_y, basket_top + 0.18), grasp_quat, base_frame), tolerance=0.02, max_steps=180)

# Stage 4: transport to basket median and release
transit_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.18), grasp_quat, base_frame), tolerance=0.02, max_steps=200)
release_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.06), grasp_quat, base_frame), tolerance=0.02, max_steps=150)
open_gripper()
retract_res = move_to_pose(Pose((basket_x, basket_y, basket_top + 0.22), grasp_quat, base_frame), tolerance=0.02, max_steps=150)

result = {
    "candidates": candidates,
    "selected_target": chosen,
    "grasp_converged": bool(grasp_res.ok),
    "lift_converged": bool(lift_res.ok),
}
'''

DRAWER_V00_CODE = '''# drawer v00_initial.py: whole-mask thin-Z gate (<= 0.04m) rejects all handle masks -> 0 motion steps
context = get_task_context()
state = get_robot_state()
obs = get_observation()
base_frame = state.base_frame
camera = "agentview"

prompts = ("drawer handle", "metal handle", "handle", "drawer pull")
bar_candidates = []
rejected_spans = []
for prompt in prompts:
    seg = segment_text(camera, prompt)
    if not seg.ok:
        continue
    for mask in seg.segmentations[:5]:
        cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
        if len(pts) < 25:
            continue
        zs = [p[2] for p in pts]
        z_span = max(zs) - min(zs)
        if z_span <= 0.04:
            bar_candidates.append({"prompt": prompt, "z_span": round(z_span, 4), "pts": pts})
        else:
            rejected_spans.append(round(z_span, 4))

cab = localize_object("cabinet", camera_name=camera, target_frame=base_frame)

if not bar_candidates:
    result = {
        "bar_candidates": [],
        "levels": [],
        "rejected_z_spans": rejected_spans[:6],
        "notes": ["no thin handle-bar segmentation: drawer handle not located"],
    }
else:
    chosen = bar_candidates[0]
    cx = sum(p[0] for p in chosen["pts"]) / len(chosen["pts"])
    cy = sum(p[1] for p in chosen["pts"]) / len(chosen["pts"])
    cz = sum(p[2] for p in chosen["pts"]) / len(chosen["pts"])
    quat = state.end_effector_poses["primary"].quaternion_wxyz
    open_gripper()
    move_to_pose(Pose((cx, cy + 0.10, cz), quat, base_frame), tolerance=0.01, max_steps=150)
    move_to_pose(Pose((cx, cy, cz), quat, base_frame), tolerance=0.01, max_steps=150)
    close_gripper()
    move_to_pose(Pose((cx, cy + 0.16, cz), quat, base_frame), tolerance=0.02, max_steps=200)
    open_gripper()
    result = {"bar_candidates": len(bar_candidates)}
'''

DRAWER_V01_CODE = '''# drawer v01_handle_gate.py: fixes perception, but issues single unverified approach & unverified drag
context = get_task_context()
state = get_robot_state()
obs = get_observation()
base_frame = state.base_frame
camera = "agentview"
quat_raw = state.end_effector_poses["primary"].quaternion_wxyz
qn = (sum(float(v) * float(v) for v in quat_raw)) ** 0.5
orientation = [float(v) / qn for v in quat_raw]

def quantile(vals, frac):
    s = sorted(float(v) for v in vals)
    return s[int((len(s) - 1) * frac)] if s else 0.0

# Stage 1: consensus handle clusters & protruding slab
prompts = ("drawer handle", "metal handle", "handle", "drawer pull")
clusters = []
for prompt in prompts:
    seg = segment_text(camera, prompt)
    if not seg.ok or not seg.segmentations:
        continue
    top_s = max(float(m.score) for m in seg.segmentations[:5])
    for mask in seg.segmentations[:5]:
        if float(mask.score) < 0.5 * top_s:
            continue
        cloud = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in cloud.points]
        if len(pts) < 25:
            continue
        cz = quantile([p[2] for p in pts], 0.5)
        matched = None
        for cl in clusters:
            if abs(cl["cz"] - cz) <= 0.035:
                matched = cl
                break
        if matched is None:
            clusters.append({"cz": cz, "prompts": [prompt], "pts": list(pts)})
        else:
            matched["pts"].extend(pts)
            if prompt not in matched["prompts"]:
                matched["prompts"].append(prompt)

consensus = [c for c in clusters if len(c["prompts"]) >= 2]
consensus.sort(key=lambda c: c["cz"])
middle = consensus[len(consensus) // 2]

ys = [p[1] for p in middle["pts"]]
y_cut = quantile(ys, 0.2) + 0.5 * (quantile(ys, 0.98) - quantile(ys, 0.2))
slab = [p for p in middle["pts"] if p[1] >= y_cut]
hx = quantile([p[0] for p in slab], 0.5)
hy = quantile([p[1] for p in slab], 0.5)
hz = quantile([p[2] for p in slab], 0.5)
bar_len = max(p[0] for p in slab) - min(p[0] for p in slab)
drag_dist = max(0.12, min(0.26, 2.0 * bar_len))

solved = solve_ik(Pose((hx, hy, hz), orientation, base_frame))

# Stage 2: single-shot hover, standoff, contact (does NOT check servo shortfall!)
open_gripper()
hover_res = move_to_pose(Pose((hx, hy + 0.10, hz + 0.06), orientation, base_frame), tolerance=0.015, max_steps=150)
stand_res = move_to_pose(Pose((hx, hy + 0.10, hz), orientation, base_frame), tolerance=0.01, max_steps=150)
contact_res = move_to_pose(Pose((hx, hy, hz), orientation, base_frame), tolerance=0.005, max_steps=120)

# Stage 3: close gripper (does NOT verify jaw > empty_jaw!) + 3 staged pulls
close_res = close_gripper()
jaw_after_close = float(get_robot_state().gripper_positions["primary"])

pull_records = []
for frac in (0.4, 0.75, 1.0):
    p_res = move_to_pose(
        Pose((hx, hy + frac * drag_dist, hz), orientation, base_frame),
        tolerance=0.015,
        max_steps=150,
    )
    pull_records.append({
        "frac": frac,
        "ok": bool(p_res.ok),
        "jaw": round(float(get_robot_state().gripper_positions["primary"]), 3),
    })

# Stage 4: release, retreat, and re-observe displacement
open_gripper()
retreat_res = move_to_pose(Pose((hx, hy + drag_dist + 0.08, hz + 0.06), orientation, base_frame), tolerance=0.02, max_steps=150)

re_seg = segment_text(camera, "drawer handle")
disp_m = 0.0
if re_seg.ok:
    for mask in re_seg.segmentations[:5]:
        c2 = mask_to_point_cloud(mask, camera, target_frame=base_frame)
        pts2 = [(float(p[0]), float(p[1]), float(p[2])) for p in c2.points]
        cz2 = quantile([p[2] for p in pts2], 0.5)
        if abs(cz2 - middle["cz"]) <= 0.04:
            ys2 = [p[1] for p in pts2]
            y_cut2 = quantile(ys2, 0.2) + 0.5 * (quantile(ys2, 0.98) - quantile(ys2, 0.2))
            slab2 = [p for p in pts2 if p[1] >= y_cut2]
            disp_m = quantile([p[1] for p in slab2], 0.5) - hy
            break

result = {
    "levels": [round(c["cz"], 3) for c in consensus],
    "handle": [round(hx, 4), round(hy, 4), round(hz, 4)],
    "contact_ok": bool(contact_res.ok),
    "jaw_after_close": round(jaw_after_close, 3),
    "pulls": pull_records,
    "displacement_m": round(disp_m, 4),
}
'''


@dataclass
class EpisodeSpec:
    episode_id: str
    suite: str
    task_id: int
    task_name: str
    language: str
    scenario: str
    seed: int
    program_source_path: Path
    gt_has_fault: bool
    gt_fault_type: str
    gt_symptom_phase: str
    gt_root_cause_phase: str
    gt_root_cause_keywords: list[str]
    gt_compound_phases: list[str] = field(default_factory=list)
    gt_notes: str = ""


def run_one_episode(spec: EpisodeSpec, out_root: Path) -> Path:
    ep_out = out_root / spec.episode_id
    if ep_out.exists():
        shutil.rmtree(ep_out)
    recorder = RunRecorder(
        output_root=ep_out,
        benchmark="libero-pro",
        suite=spec.suite,
        task_id=spec.task_id,
        task_name=spec.task_name,
        seed=spec.seed,
        max_steps=2000,
        camera_width=CAM_WIDTH,
        camera_height=CAM_HEIGHT,
        init_mode="seeded",
        flat_layout=True,
        capture_videos=False,
        providers={"segmentation": "sam3", "ik": ("pyroki",)},
    )
    adapter = ReplayManipAdapter(
        suite=spec.suite,
        task_id=spec.task_id,
        task_name=spec.task_name,
        language=spec.language,
        scenario=spec.scenario,
        seed=spec.seed,
        recorder=recorder,
    )
    adapter.reset(None, spec.seed)
    sam3 = TracedProvider(ReplaySam3Provider(adapter), recorder, "sam3")
    pyroki = TracedProvider(ReplayIKProvider(), recorder, "pyroki")
    api = CapApi(
        adapter,
        segmentation_provider=sam3,
        ik_providers={"pyroki": pyroki},
        default_camera="agentview",
        recorder=recorder,
    )

    try:
        exec_res = run_program_with_api(
            api=api,
            program_path=spec.program_source_path,
            recorder=recorder,
        )
    except StepLimitReached as exc:
        recorder.finalize(
            program_ok=False,
            task_success=False,
            termination_reason="step_limit",
            program_result=None,
            error={"message": str(exc)},
        )
        return recorder.root

    task_ok = bool(adapter.check_success())
    if not exec_res.ok:
        term = "program_error"
    elif task_ok:
        term = "task_succeeded"
    else:
        term = "program_completed"

    recorder.finalize(
        program_ok=exec_res.ok,
        task_success=task_ok,
        termination_reason=term,
        program_result=exec_res.result,
        error=None
        if exec_res.error is None
        else {"code": exec_res.error.code.value, "message": exec_res.error.message},
    )
    return recorder.root


def main() -> int:
    prog_dir = ROOT / "data" / "programs"
    prog_dir.mkdir(parents=True, exist_ok=True)

    p_soup_v00 = prog_dir / "soup_v00_initial.py"
    p_soup_v00.write_text(SOUP_V00_CODE, encoding="utf-8")
    p_soup_v01 = prog_dir / "soup_v01_wrong_object.py"
    p_soup_v01.write_text(SOUP_V01_CODE, encoding="utf-8")
    p_soup_v02 = WORKSPACE / "validation-reports/dsh-soup-20261111/fix_code.py"

    p_drawer_v00 = prog_dir / "drawer_v00_initial.py"
    p_drawer_v00.write_text(DRAWER_V00_CODE, encoding="utf-8")
    p_drawer_v01 = prog_dir / "drawer_v01_handle_gate.py"
    p_drawer_v01.write_text(DRAWER_V01_CODE, encoding="utf-8")
    p_drawer_v02 = WORKSPACE / "validation-reports/dsh-drawer-20261111/fix_code.py"

    drawer_lang = "Open the middle layer of the drawer"
    soup_lang = "Pick up the alphabet soup and place it in the basket"

    specs = [
        EpisodeSpec(
            "ep01_soup_v00_seed51",
            "libero_object_swap",
            0,
            "pick_alphabet_soup",
            soup_lang,
            "soup_v00_seed51",
            51,
            p_soup_v00,
            gt_has_fault=True,
            gt_fault_type="program_runtime_error",
            gt_symptom_phase="program_init",
            gt_root_cause_phase="program_init",
            gt_root_cause_keywords=["import", "SystemError", "program_error"],
            gt_compound_phases=["program_init"],
            gt_notes="Restricted executor crashes on import math before any tool call.",
        ),
        EpisodeSpec(
            "ep02_drawer_v00_seed51",
            "libero_goal_swap",
            0,
            "open_middle_drawer",
            drawer_lang,
            "drawer_v00_seed51",
            51,
            p_drawer_v00,
            gt_has_fault=True,
            gt_fault_type="early_perception_gate_abort",
            gt_symptom_phase="approach",
            gt_root_cause_phase="perceive",
            gt_root_cause_keywords=["z_span", "0.04", "bar_candidates", "perceive"],
            gt_compound_phases=["perceive"],
            gt_notes="Whole-mask z_span <= 0.04m rejects valid handle masks; 0 motion steps.",
        ),
        EpisodeSpec(
            "ep03_drawer_v01_seed53",
            "libero_goal_swap",
            0,
            "open_middle_drawer",
            drawer_lang,
            "drawer_v01_seed53",
            53,
            p_drawer_v01,
            gt_has_fault=True,
            gt_fault_type="non_converged_approach_causing_empty_pinch",
            gt_symptom_phase="acquire",
            gt_root_cause_phase="approach",
            gt_root_cause_keywords=["contact_res", "converge", "approach", "shortfall"],
            gt_compound_phases=["approach", "acquire"],
            gt_notes="Contact move stops 18.1mm short (ok=False); closes jaws on air (jaw=0.042).",
        ),
        EpisodeSpec(
            "ep04_drawer_v01_seed51",
            "libero_goal_swap",
            0,
            "open_middle_drawer",
            drawer_lang,
            "drawer_v01_seed51",
            51,
            p_drawer_v01,
            gt_has_fault=True,
            gt_fault_type="shallow_approach_readiness_deficit_causing_late_slip",
            gt_symptom_phase="manipulate",
            gt_root_cause_phase="approach",
            gt_root_cause_keywords=["contact_res", "approach", "shallow", "converge"],
            gt_compound_phases=["approach", "manipulate"],
            gt_notes="8.2mm contact shortfall -> shallow pinch holds in pull 1-2, slips in pull 3!",
        ),
        EpisodeSpec(
            "ep05_drawer_v01_seed52_ok",
            "libero_goal_swap",
            0,
            "open_middle_drawer",
            drawer_lang,
            "drawer_v01_seed52",
            52,
            p_drawer_v01,
            gt_has_fault=False,
            gt_fault_type="none",
            gt_symptom_phase="none",
            gt_root_cause_phase="none",
            gt_root_cause_keywords=[],
            gt_compound_phases=[],
            gt_notes="Healthy success episode on seed 52 (tests 0% false alarm).",
        ),
        EpisodeSpec(
            "ep06_drawer_v02_seed53",
            "libero_goal_swap",
            0,
            "open_middle_drawer",
            drawer_lang,
            "drawer_v02_seed53",
            53,
            p_drawer_v02,
            gt_has_fault=True,
            gt_fault_type="insufficient_final_displacement_after_slip_recovery",
            gt_symptom_phase="manipulate",
            gt_root_cause_phase="manipulate",
            gt_root_cause_keywords=["drag", "pull", "displacement", "manipulate"],
            gt_compound_phases=["manipulate"],
            gt_notes="Real 807-line v02 fix_code.py: slips, regrips, self-reports opened=True, but 0.114m < 0.130m predicate.",
        ),
        EpisodeSpec(
            "ep07_soup_v01_seed51",
            "libero_object_swap",
            0,
            "pick_alphabet_soup",
            soup_lang,
            "soup_v01_seed51",
            51,
            p_soup_v01,
            gt_has_fault=True,
            gt_fault_type="wrong_object_selection_and_unconverged_descent",
            gt_symptom_phase="manipulate",
            gt_root_cause_phase="perceive",
            gt_root_cause_keywords=["perceive", "candidates", "area", "span", "wrong_object"],
            gt_compound_phases=["perceive", "approach"],
            gt_notes="Picks green salad bottle (9mm sliver) due to untrimmed soup cloud + non-converged grasp descent.",
        ),
        EpisodeSpec(
            "ep08_soup_v02_seed51_ok",
            "libero_object_swap",
            0,
            "pick_alphabet_soup",
            soup_lang,
            "soup_v02_seed51",
            51,
            p_soup_v02,
            gt_has_fault=False,
            gt_fault_type="none",
            gt_symptom_phase="none",
            gt_root_cause_phase="none",
            gt_root_cause_keywords=[],
            gt_compound_phases=[],
            gt_notes="Real 630-line v02 fix_code.py: succeeds mid-release; post-success retract ok=False must NOT trigger false alarm!",
        ),
    ]

    runs_root = ROOT / "data" / "golden_runs"
    runs_root.mkdir(parents=True, exist_ok=True)
    gt_manifest = []

    for spec in specs:
        run_dir = run_one_episode(spec, runs_root)
        outcome = json.loads((run_dir / "outcome.json").read_text(encoding="utf-8"))
        print(
            f"[{spec.episode_id}] program_ok={outcome['program_ok']} "
            f"task_success={outcome['task_success']} steps={outcome['steps_executed']} "
            f"term={outcome['termination_reason']} -> {run_dir.relative_to(ROOT)}"
        )
        gt_manifest.append(
            {
                "episode_id": spec.episode_id,
                "run_dir": str(run_dir),
                "suite": spec.suite,
                "language": spec.language,
                "program_ok": outcome["program_ok"],
                "task_success": outcome["task_success"],
                "steps_executed": outcome["steps_executed"],
                "termination_reason": outcome["termination_reason"],
                "gt_has_fault": spec.gt_has_fault,
                "gt_fault_type": spec.gt_fault_type,
                "gt_symptom_phase": spec.gt_symptom_phase,
                "gt_root_cause_phase": spec.gt_root_cause_phase,
                "gt_root_cause_keywords": spec.gt_root_cause_keywords,
                "gt_compound_phases": spec.gt_compound_phases,
                "gt_notes": spec.gt_notes,
            }
        )

    gt_path = ROOT / "data" / "ground_truth_rubric.json"
    gt_path.write_text(json.dumps(gt_manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\nSaved ground-truth rubric ({len(gt_manifest)} episodes) to {gt_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
