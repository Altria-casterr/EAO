"""Multi-Subgoal Long-Horizon AST Stage Binder (`6–12+` Stages across sequential subgoals).

Extends Step 0's single-subgoal StageBinder to support true multi-stage long-horizon tasks such as:
  - ``libero_goal_swap:3`` (Open top drawer -> Pick bowl -> Place bowl inside drawer)
  - ``libero_10_swap:3``   (Pick black bowl -> Place in bottom drawer -> Push drawer closed)

Key upgrades:
  1. Multi-Cycle Subgoal Splitting: When ``perceive`` APIs appear after a ``manipulate`` stage AND
     further motion APIs exist downstream in the AST, starts a new subgoal cycle (``perceive_2 ->
     approach_2 -> acquire_2 -> manipulate_2``) instead of absorbing them as end-of-episode checks.
  2. Contact-Push Stage Support: Recognizes post-release ``close_gripper`` + push ``move_to_pose``
     (used to form a rigid finger blade when pushing a drawer/microwave door shut) cleanly.
  3. Explicit ``precondition_summary`` per stage matching ``Goal / Pre / Done / Readiness / Evidence``.
"""

from __future__ import annotations

import ast
from dataclasses import dataclass, field
from pathlib import Path
import sys
from typing import Any

WORKSPACE = Path(__file__).resolve().parents[2]
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from step0_attribution.core.stage_binder import (
    ACTION_OR_PERCEPTION_APIS,
    GRIPPER_CLOSE_APIS,
    GRIPPER_OPEN_APIS,
    MOTION_APIS,
    PERCEPTION_APIS,
    PLANNING_APIS,
    PlannedStage,
    StatementUnit,
    _call_name,
    _classify_unit_phase,
    _extract_defs_and_uses,
    _extract_string_literals,
)


def _classify_long_unit_phase(
    apis: list[str],
    tags: list[str],
    gripper_closed_state: bool,
    ever_moved: bool,
    ever_released: bool,
    followed_by_open_without_move: bool,
) -> str:
    """Multi-subgoal phase classifier with explicit support for contact-push / door-shut stages."""
    api_set = set(apis)
    lower_tags = " ".join(t.lower() for t in tags)
    has_motion = bool(api_set & MOTION_APIS)
    if has_motion and any(
        k in lower_tags
        for k in ("drag", "pull", "push", "shut", "close_drawer", "close_door", "transit", "place", "retract", "retreat")
    ):
        return "manipulate_motion"
    return _classify_unit_phase(
        apis,
        tags,
        gripper_closed_state,
        ever_moved,
        ever_released,
        followed_by_open_without_move,
    )


class LongHorizonStageBinder:
    """AST-grounded multi-subgoal stage binder and monotonic runtime call aligner."""

    def analyze_program(self, source_code: str) -> tuple[list[PlannedStage], str | None]:
        try:
            tree = ast.parse(source_code)
        except SyntaxError as exc:
            return [], f"SyntaxError: {exc}"

        func_defs: dict[str, ast.FunctionDef] = {
            n.name: n for n in tree.body if isinstance(n, ast.FunctionDef)
        }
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
            res = list(direct_calls.get(fname, ()))
            for child in helper_edges.get(fname, ()):
                res.extend(resolve_func_apis(child, seen))
            return res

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
            apis = set(resolve_func_apis(fname))
            phases = sum(
                [
                    bool(apis & (PERCEPTION_APIS | PLANNING_APIS)),
                    bool(apis & MOTION_APIS),
                    bool(apis & GRIPPER_CLOSE_APIS),
                    bool(apis & GRIPPER_OPEN_APIS),
                ]
            )
            atomic_stage_helpers = (
                "pinch_bar",
                "pinch_handle",
                "drag_open",
                "push_close",
                "close_drawer_step",
                "regrip",
                "re_grip",
                "move_and_measure",
            )
            return phases >= 3 and not any(k in fname.lower() for k in atomic_stage_helpers)

        def stmt_list_apis(stmts: list[ast.stmt]) -> list[str]:
            found: list[str] = []
            for s in stmts:
                for sub in ast.walk(s):
                    if isinstance(sub, ast.Call):
                        cn = _call_name(sub)
                        if cn in ACTION_OR_PERCEPTION_APIS:
                            found.append(cn)
                        elif cn in func_defs:
                            found.extend(resolve_func_apis(cn))
            return found

        def flatten_stmts(stmts: list[ast.stmt], depth: int = 0) -> list[ast.stmt]:
            if depth > 4:
                return stmts
            flat: list[ast.stmt] = []
            for st in stmts:
                if isinstance(st, ast.Try):
                    flat.extend(flatten_stmts(st.body, depth + 1))
                    continue
                if isinstance(st, ast.If):
                    b_apis = stmt_list_apis(st.body)
                    o_apis = stmt_list_apis(st.orelse)
                    if o_apis and not b_apis:
                        flat.append(st)
                        flat.extend(flatten_stmts(st.orelse, depth + 1))
                        continue
                    if b_apis and not o_apis and any(a in MOTION_APIS for a in b_apis) and len(st.body) >= 3:
                        flat.extend(flatten_stmts(st.body, depth + 1))
                        continue
                    if b_apis and o_apis:
                        flat.extend(flatten_stmts(st.body, depth + 1))
                        flat.extend(flatten_stmts(st.orelse, depth + 1))
                        continue
                expanded = False
                for sub in ast.walk(st):
                    if isinstance(sub, ast.Call):
                        cname = _call_name(sub)
                        if cname in func_defs and is_multiphase_orchestrator(cname):
                            flat.extend(flatten_stmts(func_defs[cname].body, depth + 1))
                            expanded = True
                            break
                if not expanded:
                    flat.append(st)
            return flat

        ignore_names = set(func_defs.keys()) | set(dir(__builtins__))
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
            followed_by_open_no_move = False
            if "close_gripper" in apis and not (set(apis) & MOTION_APIS):
                for _, fut_apis, _, _, _, _ in raw_items[i + 1 : i + 5]:
                    if set(fut_apis) & MOTION_APIS:
                        break
                    if "open_gripper" in fut_apis:
                        followed_by_open_no_move = True
                        break

            # Reset subgoal cycle state when starting a new subgoal's perception or post-release re-close!
            has_fut_motion = any(
                bool(set(fut_a) & MOTION_APIS) for _, fut_a, _, _, _, _ in raw_items[i + 1 :]
            )
            if has_fut_motion and (
                (ever_moved and (set(apis) & PERCEPTION_APIS) and not gripper_closed)
                or (ever_released and "close_gripper" in apis)
            ):
                ever_moved = False
                ever_released = False
                gripper_closed = False

            phase = _classify_long_unit_phase(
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

        stages = self._group_multi_subgoal_units(units)
        self._compute_dataflow_dag(stages)
        return stages, None

    def _has_downstream_motion(self, units: list[StatementUnit], start_idx: int) -> bool:
        for u in units[start_idx:]:
            if set(u.apis) & MOTION_APIS:
                return True
        return False

    def _has_downstream_subgoal(self, units: list[StatementUnit], start_idx: int) -> bool:
        """True if remaining units contain a new physical subgoal (gripper op or >=2 motion statements),
        excluding a single end-of-episode retreat/survey statement."""
        motion_units = 0
        for u in units[start_idx:]:
            aset = set(u.apis)
            if aset & (GRIPPER_CLOSE_APIS | GRIPPER_OPEN_APIS):
                return True
            if aset & MOTION_APIS:
                motion_units += 1
                if motion_units >= 2:
                    return True
        return False

    def _group_multi_subgoal_units(self, units: list[StatementUnit]) -> list[PlannedStage]:
        buckets: list[tuple[str, list[StatementUnit]]] = []
        idx = 0
        n = len(units)

        while idx < n:
            u = units[idx]
            if u.phase_hint == "aux":
                if buckets:
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("perceive", [u]))
                idx += 1
                continue

            if u.phase_hint in ("perceive", "manipulate_reobserve"):
                if buckets and buckets[-1][0] == "perceive":
                    buckets[-1][1].append(u)
                elif buckets and buckets[-1][0] == "manipulate":
                    # Crucial long-horizon check: only start Subgoal K+1 perception if a real subgoal follows
                    # (not just a single trailing retreat move at end of episode!)
                    if self._has_downstream_subgoal(units, idx + 1):
                        buckets.append(("perceive", [u]))
                    else:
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
                acq_units = [u]
                idx += 1
                while idx < n and units[idx].phase_hint == "aux":
                    acq_units.append(units[idx])
                    idx += 1
                if idx < n and units[idx].phase_hint == "lift_motion":
                    acq_units.append(units[idx])
                    idx += 1
                    while (
                        idx < n
                        and units[idx].phase_hint in ("aux", "perceive", "manipulate_reobserve")
                        and not self._has_downstream_motion(units, idx + 1)
                    ):
                        acq_units.append(units[idx])
                        idx += 1
                buckets.append(("acquire", acq_units))
                continue

            if u.phase_hint in ("lift_motion", "manipulate_motion", "release_open"):
                if buckets and buckets[-1][0] == "manipulate":
                    buckets[-1][1].append(u)
                else:
                    buckets.append(("manipulate", [u]))
                idx += 1
                continue

            idx += 1

        non_empty = [b for b in buckets if any(x.apis for x in b[1])]
        if not non_empty and buckets:
            non_empty = buckets[:1]

        # Cap overly fragmented stages > 10 by merging adjacent identical phases
        merged: list[tuple[str, list[StatementUnit]]] = []
        for ph, bu in non_empty:
            if merged and merged[-1][0] == ph:
                merged[-1][1].extend(bu)
            else:
                merged.append((ph, bu))

        # Absorb any intermediate `perceive` sandwiched directly between `acquire` and `manipulate`
        # (post-grasp hold check / target refresh while still holding object) so optional branches never go NOT_REACHED
        compacted: list[tuple[str, list[StatementUnit]]] = []
        m_i = 0
        while m_i < len(merged):
            if (
                m_i + 2 < len(merged)
                and merged[m_i][0] == "acquire"
                and merged[m_i + 1][0] == "perceive"
                and merged[m_i + 2][0] == "manipulate"
            ):
                comb = list(merged[m_i][1]) + list(merged[m_i + 1][1])
                compacted.append(("acquire", comb))
                m_i += 2
                continue
            compacted.append(merged[m_i])
            m_i += 1
        merged = compacted

        # Merge any trailing chain of `approach` / `perceive` survey/retreat buckets (without `close_gripper`)
        # after the final `manipulate` stage right into that final `manipulate` stage
        manip_indices = [k for k, (ph, _) in enumerate(merged) if ph == "manipulate"]
        if manip_indices:
            last_m = manip_indices[-1]
            if last_m + 1 < len(merged):
                tail_buckets = merged[last_m + 1 :]
                tail_phases_ok = all(ph in ("approach", "perceive") for ph, _ in tail_buckets)
                tail_has_close = any("close_gripper" in u.apis for _, bu in tail_buckets for u in bu)
                if tail_phases_ok and not tail_has_close:
                    for _, bu in tail_buckets:
                        merged[last_m][1].extend(bu)
                    merged = merged[: last_m + 1]

        planned: list[PlannedStage] = []
        phase_counts: dict[str, int] = {}
        for s_idx, (phase, b_units) in enumerate(merged):
            phase_counts[phase] = phase_counts.get(phase, 0) + 1
            suffix = "" if phase_counts[phase] == 1 else f"_{phase_counts[phase]}"
            sid = f"S{s_idx + 1}_{phase}{suffix}"
            api_units = [u for u in b_units if u.apis] or b_units
            spans = [(min(u.lineno for u in api_units), max(u.end_lineno for u in api_units))]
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
        boilerplate = {
            "context",
            "state",
            "obs",
            "observation",
            "base_frame",
            "BASE_FRAME",
            "camera",
            "CAMERA",
            "report",
            "result",
        }
        for j, st_j in enumerate(stages):
            for i in range(j):
                st_i = stages[i]
                shared = sorted((st_i.assigned_vars & st_j.loaded_vars) - boilerplate)
                if shared:
                    st_j.dataflow_in[st_i.stage_id] = shared

    def align_calls_to_stages(self, stages: list[PlannedStage], top_calls: list[Any]) -> None:
        """Monotonically align executed top-level public API calls onto multi-subgoal PlannedStages."""
        if not stages:
            return
        for st in stages:
            st.matched_call_indices.clear()
            st.execution_state = "NOT_REACHED"

        actionable_calls = [
            (idx, c) for idx, c in enumerate(top_calls) if c.name in ACTION_OR_PERCEPTION_APIS
        ]
        if not actionable_calls:
            return

        stage_ptr = 0
        phys_apis = MOTION_APIS | GRIPPER_OPEN_APIS | GRIPPER_CLOSE_APIS
        for pos_idx, (call_idx, call) in enumerate(actionable_calls):
            cname = call.name
            future_names = [c.name for _, c in actionable_calls[pos_idx + 1 :]]
            while stage_ptr + 1 < len(stages):
                cur_st = stages[stage_ptr]
                nxt_st = stages[stage_ptr + 1]

                # 0a. Bypassed optional helper stage (0 matched calls): never force an impossible
                # API into a non-acquire branch (e.g. skipped `move_torso` or helper move)
                # when an immediately following stage in the same subgoal expects `cname`.
                if (
                    not cur_st.matched_call_indices
                    and cname not in cur_st.expected_apis
                    and cur_st.phase != "acquire"
                ):
                    if cname in nxt_st.expected_apis:
                        stage_ptr += 1
                        continue
                    if (
                        stage_ptr + 2 < len(stages)
                        and nxt_st.phase != "acquire"
                        and cname not in nxt_st.expected_apis
                        and cname in stages[stage_ptr + 2].expected_apis
                    ):
                        stage_ptr += 2
                        continue

                # 0b. Sound AST Feasibility Rule: if `cur_st` has already matched >=1 call and `cname`
                # does NOT appear anywhere in `cur_st.expected_apis`, while a downstream stage DOES
                # expect `cname`, `cur_st` cannot possibly emit `cname` -> must advance!
                # Exception: keep in-place pre-pose perception/IK refinement attached to `approach`
                # rather than jumping over an immediately following `acquire` (`close_gripper`) stage.
                if (
                    cur_st.matched_call_indices
                    and cname not in cur_st.expected_apis
                    and any(cname in s.expected_apis for s in stages[stage_ptr + 1 :])
                ):
                    if (
                        cur_st.phase == "approach"
                        and nxt_st.phase == "acquire"
                        and cname in (PERCEPTION_APIS | PLANNING_APIS)
                        and any(fn in GRIPPER_CLOSE_APIS for fn in future_names)
                    ):
                        break
                    stage_ptr += 1
                    continue

                # 1. Perceive -> Approach/Acquire/Manipulate
                if cur_st.phase == "perceive" and cname in (
                    MOTION_APIS | GRIPPER_OPEN_APIS | GRIPPER_CLOSE_APIS
                ):
                    stage_ptr += 1
                    continue

                # 2. Manipulate -> Next Subgoal's Perceive / Approach!
                if cur_st.phase == "manipulate" and cur_st.matched_call_indices:
                    has_moved_in_manip = any(
                        top_calls[i].name in MOTION_APIS for i in cur_st.matched_call_indices
                    )
                    has_released_in_manip = any(
                        top_calls[i].name in GRIPPER_OPEN_APIS for i in cur_st.matched_call_indices
                    )
                    expect_release = any(a in GRIPPER_OPEN_APIS for a in cur_st.expected_apis)
                    if nxt_st.phase == "perceive" and cname in PERCEPTION_APIS and has_moved_in_manip:
                        # Advance into Subgoal K+1 perception once release happened (or no release expected)
                        if (not expect_release) or has_released_in_manip:
                            stage_ptr += 1
                            continue
                    if nxt_st.phase in ("approach", "acquire") and has_moved_in_manip and has_released_in_manip:
                        if cname in (MOTION_APIS | GRIPPER_CLOSE_APIS) and len(cur_st.matched_call_indices) >= 2:
                            stage_ptr += 1
                            continue

                # 3. Approach -> Perceive / Acquire / Manipulate
                if cur_st.phase == "approach" and nxt_st.phase == "perceive":
                    if cur_st.matched_call_indices and cname in PERCEPTION_APIS:
                        if cname not in cur_st.expected_apis:
                            stage_ptr += 1
                            continue
                        last_in_cur = top_calls[cur_st.matched_call_indices[-1]].name
                        if last_in_cur in MOTION_APIS and cname in nxt_st.expected_apis:
                            next_phys = next((fn for fn in future_names if fn in phys_apis), None)
                            nxt_motion_st = next(
                                (s for s in stages[stage_ptr + 1 :] if set(s.expected_apis) & phys_apis),
                                None,
                            )
                            nxt_motion_apis = set(nxt_motion_st.expected_apis) if nxt_motion_st else set()
                            if (
                                next_phys is None
                                or next_phys not in cur_st.expected_apis
                                or next_phys in nxt_motion_apis
                            ):
                                stage_ptr += 1
                                continue

                if cur_st.phase == "approach" and nxt_st.phase == "acquire":
                    nxt_starts_with_close = bool(
                        nxt_st.expected_apis and nxt_st.expected_apis[0] in GRIPPER_CLOSE_APIS
                    )
                    cur_expects_moves = any(a in MOTION_APIS for a in cur_st.expected_apis)
                    cur_expects_close = any(a in GRIPPER_CLOSE_APIS for a in cur_st.expected_apis)
                    has_moved_in_app = any(
                        top_calls[i].name in MOTION_APIS for i in cur_st.matched_call_indices
                    )
                    has_closed_in_app = any(
                        top_calls[i].name in GRIPPER_CLOSE_APIS for i in cur_st.matched_call_indices
                    )
                    if not cur_expects_moves and cname in MOTION_APIS and cur_st.matched_call_indices:
                        stage_ptr += 1
                        continue
                    if cur_expects_close and has_closed_in_app and cname in phys_apis:
                        stage_ptr += 1
                        continue
                    if (
                        nxt_starts_with_close
                        and cname in GRIPPER_CLOSE_APIS
                        and has_moved_in_app
                        and not (cur_expects_close and not has_closed_in_app)
                    ):
                        stage_ptr += 1
                        continue

                if cur_st.phase == "approach" and nxt_st.phase == "manipulate":
                    if cur_st.matched_call_indices and cname in MOTION_APIS and len(cur_st.matched_call_indices) >= len(cur_st.expected_apis):
                        stage_ptr += 1
                        continue

                # 4. Acquire -> Perceive / Manipulate / Approach (keeping empty-pinch open->move->close retries inside Acquire!)
                if cur_st.phase == "acquire":
                    has_closed_in_acq = any(
                        top_calls[i].name in GRIPPER_CLOSE_APIS for i in cur_st.matched_call_indices
                    )
                    expect_lift_in_acq = any("lift" in t.lower() for t in cur_st.tag_hints)
                    cur_seg_expected = sum(1 for a in cur_st.expected_apis if a == "segment_text")
                    motion_after_close = 0
                    seg_after_close = 0
                    seen_close = False
                    for i in cur_st.matched_call_indices:
                        tn = top_calls[i].name
                        if tn in GRIPPER_CLOSE_APIS:
                            seen_close = True
                            motion_after_close = 0
                            seg_after_close = 0
                        elif tn in GRIPPER_OPEN_APIS:
                            seen_close = False
                        elif seen_close and tn in MOTION_APIS:
                            motion_after_close += 1
                        elif seen_close and tn == "segment_text":
                            seg_after_close += 1
                    last_in_acq = (
                        top_calls[cur_st.matched_call_indices[-1]].name
                        if cur_st.matched_call_indices
                        else ""
                    )
                    still_retrying_open = last_in_acq in GRIPPER_OPEN_APIS
                    if has_closed_in_acq and not still_retrying_open:
                        lift_done = (motion_after_close >= 1) or (not expect_lift_in_acq)
                        if nxt_st.phase == "perceive":
                            if lift_done and cname == "segment_text" and seg_after_close >= cur_seg_expected:
                                stage_ptr += 1
                                continue
                            if lift_done and cname in MOTION_APIS and motion_after_close >= 2:
                                stage_ptr += 1
                                continue
                        elif nxt_st.phase in ("manipulate", "approach"):
                            if lift_done and cname in (MOTION_APIS | GRIPPER_OPEN_APIS):
                                stage_ptr += 1
                                continue

                break

            stages[stage_ptr].matched_call_indices.append(call_idx)

        for st in stages:
            st.execution_state = "EXECUTED" if st.matched_call_indices else "NOT_REACHED"
