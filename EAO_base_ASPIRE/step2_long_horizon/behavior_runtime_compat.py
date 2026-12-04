"""Process-local BEHAVIOR runtime adapter shared identically by both methods."""
from __future__ import annotations

import sys
import resource
from cap_harness.behavior.planning import OmniGibsonCuroboPlanner
from cap_harness.runtime import ProgramExecutor

native_compute = OmniGibsonCuroboPlanner._compute


def compute(self,*args,**kwargs):
    seed = kwargs.get('initial_joint_pos')
    if seed is not None and seed.ndim == 2 and seed.shape[0] == 1:
        kwargs['initial_joint_pos'] = seed[0]
    return native_compute(self,*args,**kwargs)


OmniGibsonCuroboPlanner._compute = compute
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
native_traced_tool = ProgramExecutor._recorded_tool_call


def traced_tool(self,name,function,args,kwargs):
    body_motion = name in {'behavior.navigate_to_pose','behavior.move_torso','behavior.reset_torso'}
    if body_motion and self._recorder is not None:
        self._recorder.keyframe('before-'+name)
    try:
        return native_traced_tool(self,name,function,args,kwargs)
    finally:
        if body_motion and self._recorder is not None:
            self._recorder.keyframe('after-'+name)


ProgramExecutor._recorded_tool_call = traced_tool

from cap_harness.cli import main
if __name__ == '__main__':
    sys.exit(main())
