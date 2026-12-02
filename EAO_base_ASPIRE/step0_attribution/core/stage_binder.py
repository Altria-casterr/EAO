"""AST-based Stage Binder & Inter-Stage Dataflow DAG Extractor (obeying ASPIRE API boundaries).

Key design principles:
1. Never split inside an atomic ASPIRE public API call.
2. Parse ``source/program.py`` AST first to extract ``PlannedStage`` templates (including transitive
   resolution of helper functions and automatic expansion of multi-phase orchestrator functions), so
   early-exit episodes with 0 motion calls still expose ``NOT_REACHED`` downstream stages.
3. Apply Observability-Aligned Boundary Snapping: any ``close_gripper`` / ``set_gripper(0.0)`` action
   absorbs the immediately following displacement motion (e.g. ``lift`` or first ``pull``) and any
   immediate re-observation check so the stage ends at a visually & proprioceptively identifiable state.
4. Extract static AST variable ``Def-Use`` chains across stages to form ``DataflowDAG``.
"""

from __future__ import annotations

import ast
from dataclasses import dataclass, field
from typing import Any

PERCEPTION_APIS = frozenset(
    {
        "segment_text",
        "segment_points",
        "mask_to_point_cloud",
        "crop_point_cloud",
        "estimate_geometry",
        "localize_object",
        "generate_grasps",
        "select_grasp",
    }
)
PLANNING_APIS = frozenset({"solve_ik", "plan_motion", "plan_synchronized_motion"})
MOTION_APIS = frozenset(
    {
        "move_to_pose",
        "move_to_joints",
        "move_synchronized",
        "execute_trajectory",
        "go_home",
        "navigate_to_pose",
        "move_torso",
        "reset_torso",
    }
)
GRIPPER_CLOSE_APIS = frozenset({"close_gripper"})
GRIPPER_OPEN_APIS = frozenset({"open_gripper"})
GRIPPER_SET_APIS = frozenset({"set_gripper", "set_grippers"})
STEP_APIS = frozenset({"step"})
STATE_READ_APIS = frozenset({"get_task_context", "get_observation", "get_robot_state"})

ACTION_OR_PERCEPTION_APIS = (
    PERCEPTION_APIS
    | PLANNING_APIS
    | MOTION_APIS
    | GRIPPER_CLOSE_APIS
    | GRIPPER_OPEN_APIS
    | GRIPPER_SET_APIS
    | STEP_APIS
)

ALL_PUBLIC_APIS = ACTION_OR_PERCEPTION_APIS | STATE_READ_APIS


@dataclass
class StatementUnit:
    lineno: int
    end_lineno: int
    helper_lines: list[tuple[int, int]]
    apis: list[str]
    phase_hint: str  # "perceive" | "approach" | "acquire_close" | "motion" | "release_open" | "aux"
    assigned_vars: set[str]
    loaded_vars: set[str]
    tag_hints: list[str]


@dataclass
class PlannedStage:
    stage_id: str
    index: int
    phase: str  # "perceive" | "approach" | "acquire" | "manipulate"
    line_spans: list[tuple[int, int]]
    expected_apis: list[str]
    tag_hints: list[str]
    assigned_vars: set[str] = field(default_factory=set)
    loaded_vars: set[str] = field(default_factory=set)
    dataflow_in: dict[str, list[str]] = field(default_factory=dict)  # upstream_stage_id -> [vars]
    # Populated during runtime trace alignment:
    matched_call_indices: list[int] = field(default_factory=list)
    execution_state: str = "NOT_REACHED"  # "EXECUTED" | "PARTIAL" | "NOT_REACHED"

    @property
    def primary_line_span(self) -> tuple[int, int]:
        if not self.line_spans:
            return (1, 1)
        # First span is always the contiguous orchestration statement range in the main flow
        return self.line_spans[0]


def _call_name(node: ast.Call) -> str | None:
    if isinstance(node.func, ast.Name):
        return node.func.id
    if isinstance(node.func, ast.Attribute):
        return node.func.attr
    return None


def _extract_string_literals(node: ast.AST) -> list[str]:
    out: list[str] = []
    for sub in ast.walk(node):
        if isinstance(sub, ast.Constant) and isinstance(sub.value, str) and len(sub.value) <= 40:
            out.append(sub.value)
    return out


def _extract_defs_and_uses(node: ast.AST, ignore_names: set[str]) -> tuple[set[str], set[str]]:
    defs: set[str] = set()
    uses: set[str] = set()
    for sub in ast.walk(node):
        if isinstance(sub, ast.Name):
            if sub.id in ignore_names or sub.id in ALL_PUBLIC_APIS:
                continue
            if isinstance(sub.ctx, ast.Store):
                defs.add(sub.id)
            elif isinstance(sub.ctx, ast.Load):
                uses.add(sub.id)
    return defs, uses


def _classify_unit_phase(
    apis: list[str],
    tags: list[str],
    gripper_closed_state: bool,
    ever_moved: bool,
    ever_released: bool,
    followed_by_open_without_move: bool,
) -> str:
    api_set = set(apis)
    lower_tags = " ".join(t.lower() for t in tags)

    has_close = "close_gripper" in api_set
    has_open = "open_gripper" in api_set
    has_motion = bool(api_set & MOTION_APIS)
    has_perceive = bool(api_set & PERCEPTION_APIS)

    # Explicit stage-role helper names take priority over incidental recovery calls inside them
    if has_motion and any(k in lower_tags for k in ("drag", "pull", "transit", "place", "retract", "retreat")):
        return "manipulate_motion"
    if has_close and any(k in lower_tags for k in ("pinch", "grasp", "grab")):
        return "acquire_close"

    # Free-space grip calibration (before any arm motion, or close immediately followed by open without motion)
    if has_close and (not ever_moved and not has_motion or followed_by_open_without_move):
        return "approach"
    if has_open and not ever_moved and not gripper_closed_state:
        return "approach"
    if has_close and not gripper_closed_state:
        return "acquire_close"
    if has_open and gripper_closed_state:
        return "release_open"
    if has_motion:
        if ever_released or gripper_closed_state:
            if any(k in lower_tags for k in ("lift",)) and not ever_released:
                return "lift_motion"
            return "manipulate_motion"
        if any(k in lower_tags for k in ("drag", "pull", "transit", "release", "place", "retract", "retreat")):
            return "manipulate_motion"
        return "approach"
    if has_perceive:
        return "manipulate_reobserve" if ever_released or gripper_closed_state else "perceive"
    if api_set & PLANNING_APIS:
        return "perceive"
    return "aux"


class StageBinder:
    """Bind an ASPIRE Python program and its recorded call sequence into structured Stages."""

    def analyze_program(self, source_code: str) -> tuple[list[PlannedStage], str | None]:
        try:
            tree = ast.parse(source_code)
        except SyntaxError as exc:
            return [], f"SyntaxError: {exc}"

        # Check restricted imports / AST validity note (still parseable for stage structure)
        func_defs: dict[str, ast.FunctionDef] = {}
        for node in tree.body:
            if isinstance(node, ast.FunctionDef):
                func_defs[node.name] = node

        # Compute transitive public API calls per helper function
        direct_calls: dict[str, list[str]] = {}
        helper_edges: dict[str, list[str]] = {}
        for fname, fnode in func_defs.items():
            pubs: list[str] = []
            helps: list[str] = []
            for sub in ast.walk(fnode):
                if isinstance(sub, ast.Call):
                    cname = _call_name(sub)
                    if cname in ACTION_OR_PERCEPTION_APIS:
                        pubs.append(cname)
                    elif cname in func_defs and cname != fname:
                        helps.append(cname)
            direct_calls[fname] = pubs
            helper_edges[fname] = helps

        def resolve_func_apis(fname: str, visited: set[str] | None = None) -> list[str]:
            seen = set(visited or ())
            if fname in seen:
                return []
            seen.add(fname)
            result = list(direct_calls.get(fname, ()))
            for child in helper_edges.get(fname, ()):
                result.extend(resolve_func_apis(child, seen))
            return result

        def resolve_func_spans(fname: str, visited: set[str] | None = None) -> list[tuple[int, int]]:
            seen = set(visited or ())
            if fname in seen or fname not in func_defs:
                return []
            seen.add(fname)
            fnode = func_defs[fname]
            spans = [(fnode.lineno, fnode.end_lineno or fnode.lineno)]
            for child in helper_edges.get(fname, ()):
                spans.extend(resolve_func_spans(child, seen))
            return spans

        def is_multiphase_orchestrator(fname: str) -> bool:
            """True if a function orchestrates >=3 distinct physical phases (like open_drawer)."""
            apis = set(resolve_func_apis(fname))
            phases = 0
            if apis & (PERCEPTION_APIS | PLANNING_APIS):
                phases += 1
            if apis & MOTION_APIS:
                phases += 1
            if apis & GRIPPER_CLOSE_APIS:
                phases += 1
            if apis & GRIPPER_OPEN_APIS:
                phases += 1
            # Distinguish multi-stage orchestrator (open_drawer) from single-stage helper (pinch_bar / drag_open)
            single_stage_names = ("pinch_bar", "pinch_handle", "drag_open", "regrip", "re_grip")
            if phases >= 3 and not any(k in fname.lower() for k in single_stage_names):
                return True
            return False

        ignore_names = set(func_defs.keys()) | set( dir(__builtins__) )

        def flatten_stmts(stmts: list[ast.stmt]) -> list[ast.stmt]:
            flat: list[ast.stmt] = []
            for st in stmts:
                if isinstance(st, ast.Try):
                    flat.extend(flatten_stmts(st.body))
                    continue
                # Expand top-level if/else branches that contain the main body (like `if not levels: ... else: open_drawer(...)`)
                if isinstance(st, ast.If):
                    body_apis = self._stmt_list_apis(st.body, func_defs, resolve_func_apis)
                    orelse_apis = self._stmt_list_apis(st.orelse, func_defs, resolve_func_apis)
                    if orelse_apis and not body_apis:
                        flat.append(st)  # keep guard marker
                        flat.extend(flatten_stmts(st.orelse))
                        continue
                    if body_apis and orelse_apis:
                        flat.extend(flatten_stmts(st.body))
                        flat.extend(flatten_stmts(st.orelse))
                        continue
                # Expand calls to multi-phase orchestrators
                expanded = False
                for sub in ast.walk(st):
                    if isinstance(sub, ast.Call):
                        cname = _call_name(sub)
                        if cname in func_defs and is_multiphase_orchestrator(cname):
                            flat.extend(flatten_stmts(func_defs[cname].body))
                            expanded = True
                            break
                if not expanded:
                    flat.append(st)
            return flat

        top_stmts = [n for n in tree.body if not isinstance(n, ast.FunctionDef)]
        ordered_stmts = flatten_stmts(top_stmts)

        raw_items: list[tuple[ast.stmt, list[str], list[tuple[int, int]], list[str], set[str], set[str]]] = []
        for st in ordered_stmts:
            apis: list[str] = []
            helper_spans: list[tuple[int, int]] = []
            tags = _extract_string_literals(st)
            for sub in ast.walk(st):
                if isinstance(sub, ast.Call):
                    cname = _call_name(sub)
                    if cname in ACTION_OR_PERCEPTION_APIS:
                        apis.append(cname)
                    elif cname in func_defs and not is_multiphase_orchestrator(cname):
                        f_apis = resolve_func_apis(cname)
                        if f_apis:
                            apis.extend(f_apis)
                            helper_spans.extend(resolve_func_spans(cname))
                            tags.append(cname)
            defs, uses = _extract_defs_and_uses(st, ignore_names)
            raw_items.append((st, apis, helper_spans, tags, defs, uses))

        units: list[StatementUnit] = []
        gripper_closed = False
        ever_moved = False
        ever_released = False
        for i, (st, apis, helper_spans, tags, defs, uses) in enumerate(raw_items):
            # Look ahead to see if a close_gripper is followed by open_gripper before any motion (calibration!)
            followed_by_open_no_move = False
            if "close_gripper" in apis and not (set(apis) & MOTION_APIS):
                for _, fut_apis, _, _, _, _ in raw_items[i + 1 : i + 5]:
                    if set(fut_apis) & MOTION_APIS:
                        break
                    if "open_gripper" in fut_apis:
                        followed_by_open_no_move = True
                        break

            phase = _classify_unit_phase(
                apis,
                tags,
                gripper_closed,
                ever_moved,
                ever_released,
                followed_by_open_no_move,
            )
            if set(apis) & MOTION_APIS:
                ever_moved = True
            if phase == "acquire_close":
                gripper_closed = True
                ever_released = False
            elif phase == "release_open":
                gripper_closed = False
                ever_released = True
            units.append(
                StatementUnit(
                    lineno=st.lineno,
                    end_lineno=st.end_lineno or st.lineno,
                    helper_lines=helper_spans,
                    apis=apis,
                    phase_hint=phase,
                    assigned_vars=defs,
                    loaded_vars=uses,
                    tag_hints=tags,
                )
            )

        stages = self._group_units_into_stages(units)
        self._compute_dataflow_dag(stages)
        return stages, None

    def _stmt_list_apis(self, stmts: list[ast.stmt], func_defs: dict[str, ast.FunctionDef], resolver) -> list[str]:
        found: list[str] = []
        for st in stmts:
            for sub in ast.walk(st):
                if isinstance(sub, ast.Call):
                    cname = _call_name(sub)
                    if cname in ACTION_OR_PERCEPTION_APIS:
                        found.append(cname)
                    elif cname in func_defs:
                        found.extend(resolver(cname))
        return found

    def _group_units_into_stages(self, units: list[StatementUnit]) -> list[PlannedStage]:
        """Group statement units into Observability-Aligned Stages obeying ASPIRE API boundaries."""
        buckets: list[tuple[str, list[StatementUnit]]] = []
        idx = 0
        n = len(units)

        while idx < n:
            u = units[idx]
            if u.phase_hint == "aux":
                # Attach pure arithmetic/geometry setup to current perceive bucket if active, else buffer
                if buckets:
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("perceive", [u]))
                idx += 1
                continue

            if u.phase_hint == "perceive":
                if buckets and buckets[-1][0] == "perceive":
                    buckets[-1][1].append(u)
                elif buckets and buckets[-1][0] == "manipulate":
                    # Post-manipulation re-observation stays at the end of manipulate stage for verification!
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("perceive", [u]))
                idx += 1
                continue

            if u.phase_hint == "approach":
                if buckets and buckets[-1][0] == "approach":
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("approach", [u]))
                idx += 1
                continue

            if u.phase_hint == "acquire_close":
                # BOUNDARY SNAPPING RULE:
                # A gripper-close unit snaps forward to absorb:
                # (a) pure hold ticks (aux/step),
                # (b) an explicit lift motion (in pick-and-place), plus any immediate post-lift perception check!
                acq_units = [u]
                idx += 1
                while idx < n and units[idx].phase_hint == "aux":
                    acq_units.append(units[idx])
                    idx += 1
                if idx < n and units[idx].phase_hint == "lift_motion":
                    acq_units.append(units[idx])
                    idx += 1
                    while idx < n and units[idx].phase_hint in ("aux", "perceive", "manipulate_reobserve"):
                        acq_units.append(units[idx])
                        idx += 1
                buckets.append(("acquire", acq_units))
                continue

            if u.phase_hint in ("lift_motion", "manipulate_motion", "release_open", "manipulate_reobserve"):
                if buckets and buckets[-1][0] == "manipulate":
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("manipulate", [u]))
                idx += 1
                continue

            idx += 1

        # Filter out stages that have zero public APIs unless they are the only stage (e.g., v00 import crash)
        non_empty = [b for b in buckets if any(x.apis for x in b[1])]
        if not non_empty and buckets:
            non_empty = buckets[:1]

        planned: list[PlannedStage] = []
        phase_counts: dict[str, int] = {}
        for s_idx, (phase, b_units) in enumerate(non_empty):
            phase_counts[phase] = phase_counts.get(phase, 0) + 1
            suffix = "" if phase_counts[phase] == 1 else f"_{phase_counts[phase]}"
            sid = f"S{s_idx + 1}_{phase}{suffix}"
            spans = [(min(u.lineno for u in b_units), max(u.end_lineno for u in b_units))]
            for u in b_units:
                for hs in u.helper_lines:
                    if hs not in spans:
                        spans.append(hs)
            apis: list[str] = []
            tags: list[str] = []
            defs: set[str] = set()
            uses: set[str] = set()
            for u in b_units:
                apis.extend(u.apis)
                tags.extend(u.tag_hints)
                defs |= u.assigned_vars
                uses |= u.loaded_vars
            planned.append(
                PlannedStage(
                    stage_id=sid,
                    index=s_idx,
                    phase=phase,
                    line_spans=spans,
                    expected_apis=apis,
                    tag_hints=tags,
                    assigned_vars=defs,
                    loaded_vars=uses,
                )
            )
        return planned

    def _compute_dataflow_dag(self, stages: list[PlannedStage]) -> None:
        """Compute static Def-Use dataflow edges S_i -> S_j across planned stages."""
        boilerplate = {"context", "state", "obs", "observation", "base_frame", "BASE_FRAME", "camera", "CAMERA", "report", "result"}
        for j, st_j in enumerate(stages):
            for i in range(j):
                st_i = stages[i]
                shared = sorted((st_i.assigned_vars & st_j.loaded_vars) - boilerplate)
                if shared:
                    st_j.dataflow_in[st_i.stage_id] = shared

    def align_calls_to_stages(self, stages: list[PlannedStage], top_calls: list[Any]) -> None:
        """Monotonically align executed top-level public API calls onto PlannedStages."""
        if not stages:
            return
        actionable_calls = [
            (idx, c) for idx, c in enumerate(top_calls) if c.name in ACTION_OR_PERCEPTION_APIS
        ]
        if not actionable_calls:
            for st in stages:
                st.execution_state = "NOT_REACHED"
            return

        # Sequential phase-cursor alignment respecting ASPIRE call order
        stage_ptr = 0
        gripper_closed_runtime = False

        for call_idx, call in actionable_calls:
            cname = call.name
            # Advance stage_ptr when call signature transitions cleanly into the next planned stage
            while stage_ptr + 1 < len(stages):
                cur_st = stages[stage_ptr]
                nxt_st = stages[stage_ptr + 1]

                # Perception -> Approach/Acquire transition: first motion or gripper call
                if cur_st.phase == "perceive" and cname in (MOTION_APIS | GRIPPER_OPEN_APIS | GRIPPER_CLOSE_APIS):
                    stage_ptr += 1
                    continue

                # Approach -> Acquire transition:
                if cur_st.phase == "approach" and nxt_st.phase == "acquire":
                    nxt_starts_with_close = bool(
                        nxt_st.expected_apis and nxt_st.expected_apis[0] in GRIPPER_CLOSE_APIS
                    )
                    cur_expects_moves = any(a in MOTION_APIS for a in cur_st.expected_apis)
                    has_moved_in_approach = any(
                        top_calls[i].name in MOTION_APIS for i in cur_st.matched_call_indices
                    )
                    if not cur_expects_moves and cname in MOTION_APIS and cur_st.matched_call_indices:
                        # Calibration-only approach finished; first motion belongs to pinch_bar (acquire)!
                        stage_ptr += 1
                        continue
                    if nxt_starts_with_close and cname in GRIPPER_CLOSE_APIS and has_moved_in_approach:
                        stage_ptr += 1
                        continue

                # Acquire -> Manipulate transition:
                if cur_st.phase == "acquire" and nxt_st.phase == "manipulate":
                    has_closed_in_acq = any(
                        top_calls[i].name in GRIPPER_CLOSE_APIS for i in cur_st.matched_call_indices
                    )
                    expect_lift_in_acq = any("lift" in t.lower() for t in cur_st.tag_hints)
                    motion_after_close = 0
                    seen_close = False
                    for i in cur_st.matched_call_indices:
                        if top_calls[i].name in GRIPPER_CLOSE_APIS:
                            seen_close = True
                        elif seen_close and top_calls[i].name in MOTION_APIS:
                            motion_after_close += 1

                    last_in_acq = (
                        top_calls[cur_st.matched_call_indices[-1]].name
                        if cur_st.matched_call_indices
                        else ""
                    )
                    still_retrying_open = last_in_acq in GRIPPER_OPEN_APIS

                    if has_closed_in_acq and not still_retrying_open:
                        if not expect_lift_in_acq and cname in MOTION_APIS:
                            stage_ptr += 1
                            continue
                        if expect_lift_in_acq and motion_after_close >= 1 and cname in MOTION_APIS:
                            stage_ptr += 1
                            continue

                break

            stages[stage_ptr].matched_call_indices.append(call_idx)
            if cname in GRIPPER_CLOSE_APIS:
                gripper_closed_runtime = True
            elif cname in GRIPPER_OPEN_APIS:
                gripper_closed_runtime = False

        for st in stages:
            if st.matched_call_indices:
                st.execution_state = "EXECUTED"
            else:
                st.execution_state = "NOT_REACHED"
