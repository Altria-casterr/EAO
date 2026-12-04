"""Replay only the corrected v06; preserve all earlier campaign artifacts."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
from pathlib import Path
import os
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from step2_long_horizon.run_round3_vanilla_isolated_video import Campaign, DEV, TEST, save, sha
from step2_long_horizon.run_round2_campaign import audit_long_program

ORIGINAL_SHA='b5faf7b4cdcc04ae8156d0618b23e2f1bed4143c912374c7b8da15b378286d3a'
FIXED_SHA='7c53445fdc3fecb678d05909b915c21e0f33ea384e068d67df3c367e4c0b7847'
SLUG='libero_10_swap_t3_bowl_bottom_drawer_close'


class Replay(Campaign):
    def prepare(self):
        original_root=Path(self.args.original_root)
        old=original_root/SLUG/'vanilla'
        if sha(old/'workspace/code/v06_repair.py')!=ORIGINAL_SHA:
            raise RuntimeError('Original v06 source changed; replay provenance no longer matches')
        self.program=self.root/'code/v06_embodiment_fix.py'
        if sha(self.program)!=FIXED_SHA:raise RuntimeError('Patched v06 source hash mismatch')
        ok,issues=audit_long_program(self.program.read_text(encoding='utf-8'),self.aspire)
        if not ok:raise RuntimeError(f'Patched v06 failed sandbox audit: {issues}')
        history=json.loads((old/'training_history.json').read_text())
        anchors=[]
        for version in history['versions']:
            if version['version']=='v06':continue
            source=Path(version['program'])
            if sha(source)!=version['program_sha256']:
                raise RuntimeError('Earlier code changed: '+version['version'])
            anchors.append({k:version[k] for k in ['version','program','program_sha256','passes','program_ok_count','sweep_dir']})
        protocol=dict(experiment='v06 minimal interface-fix replay',original_campaign_root=str(original_root),
            original_v06_sha256=ORIGINAL_SHA,patched_v06_sha256=FIXED_SHA,
            historical_versions_unchanged=anchors,stage0_enabled=True,
            stage0_reused_from=str(original_root/SLUG/'stage0'),shared_skill_library_enabled=False,
            code_generation_agent_invoked=False,other_method_evidence_used=False,
            changes=['ArmCommand uses current public RobotState.embodiment','Record direct step outcomes and typed control errors'],
            control_law_unchanged=True,contact_order_unchanged=True,stop_rules_unchanged=True,
            version_selection_not_used=True,dev_seeds=DEV,test_seeds=TEST,max_steps=2000,
            video_cameras=['agentview','robot0_eye_in_hand'])
        save(self.root/'protocol.json',protocol)
        self.status('preflight_passed','Original v00-v05 and v06 hashes verified; corrected v06 passed static sandbox audit')

    def inspect_run(self, row):
        run=Path(row['run_dir'])
        obj=json.loads((run/'source/program-result.json').read_text())
        result=obj.get('result') or {}
        diagnostics=result.get('control_diagnostics') or {}
        counts={'calls':0,'accepted':0,'rejected':0,'embodiment_mismatch':0}
        for p in (run/'trace/calls').glob('*-step'):
            if not (p/'output.json').is_file():continue
            value=json.loads((p/'output.json').read_text())
            counts['calls']+=1
            counts['accepted']+=bool(value.get('ok'))
            counts['rejected']+=not bool(value.get('ok'))
            error=value.get('error') or {}
            if 'embodiment' in str(error.get('message','')).lower():counts['embodiment_mismatch']+=1
        return dict(seed=row['seed'],task_success=row['task_success'],program_ok=row['program_ok'],
            steps_executed=row['steps_executed'],control_diagnostics=diagnostics,direct_step_trace=counts,
            self_report={k:result.get(k) for k in ['grasped','bowl_placed','drawer_closed']},
            close=result.get('close',{}),error=result.get('error'))

    def run_replay(self,preflight_only=False):
        self.prepare()
        if preflight_only:return
        devdir=self.root/'dev_v06_fixed'
        first=self.sweep(self.program,[51],devdir,'v06_fixed_first_seed')
        check=self.inspect_run(first['results']['51'])
        save(self.root/'mechanism_verification.json',check)
        if check['direct_step_trace']['embodiment_mismatch']:
            raise RuntimeError('Embodiment mismatch remains in real execution; stopping replay')
        if not check['direct_step_trace']['accepted']:
            raise RuntimeError('No direct servo action accepted on seed 51; stopping before remaining seeds')
        self.status('mechanism_verified','Real seed 51 accepted direct servo actions with no embodiment mismatch',
            first_seed_task_success=check['task_success'],direct_step_trace=check['direct_step_trace'])
        dev=self.sweep(self.program,DEV,devdir,'v06_fixed_dev15')
        dev_diagnostics=[self.inspect_run(row) for row in dev['results'].values()]
        save(self.root/'dev_diagnostics.json',dev_diagnostics)
        self.status('v06_fixed_dev_complete','15 development seeds complete with both camera videos verified',passes=dev['passes'])
        test=self.sweep(self.program,TEST,self.root/'heldout50_v06_fixed','v06_fixed_heldout50')
        test_diagnostics=[self.inspect_run(row) for row in test['results'].values()]
        save(self.root/'heldout_diagnostics.json',test_diagnostics)
        summary=dict(experiment='v06 minimal interface-fix replay',program_sha256=FIXED_SHA,
            original_v06_dev_passes=0,dev_passes=dev['passes'],dev_total=15,
            test_passes=test['passes'],test_total=50,dev_program_ok=dev['program_ok_count'],
            test_program_ok=test['program_ok_count'],video_complete_seeds=65,total_camera_videos=130,
            historical_v00_v05_preserved=True,original_v06_preserved=True,
            direct_step_trace={k:sum(x['direct_step_trace'][k] for x in dev_diagnostics+test_diagnostics)
                               for k in ['calls','accepted','rejected','embodiment_mismatch']})
        save(self.root/'replay_summary.json',summary)
        self.status('complete','Corrected v06 completed 15 development and 50 test seeds; all videos verified',summary=summary)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--original-root',default='/data/ws/EAO/eao_contract_eval/round3_campaigns/libero10_t3_6rounds')
    p.add_argument('--campaign-root',default='/data/ws/EAO/eao_contract_eval/round3_campaigns/libero10_t3_6rounds/v06_embodiment_replay_20261201')
    p.add_argument('--aspire-root',default='/home/amax/ws/EAO/ASPIRE')
    p.add_argument('--gpu',type=int,default=3)
    p.add_argument('--preflight-only',action='store_true')
    args=p.parse_args();c=Replay(args)
    with (c.control/'campaign.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        save(c.control/'process.json',dict(pid=os.getpid(),started_at=datetime.now(timezone.utc).isoformat()))
        try:c.run_replay(args.preflight_only)
        except Exception as error:
            c.status('failed',str(error));raise


if __name__=='__main__':main()
