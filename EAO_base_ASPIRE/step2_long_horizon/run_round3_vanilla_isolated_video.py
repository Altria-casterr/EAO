"""Six vanilla repair rounds with a mount-isolated developer and mandatory videos."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from step2_long_horizon.run_round2_campaign import audit_long_program, SANDBOX_RULES_REMINDER

SLUG = 'libero_10_swap_t3_bowl_bottom_drawer_close'
DEV = list(range(51, 66))
TEST = list(range(1, 51))
CAMERAS = ('agentview', 'robot0_eye_in_hand')


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    tmp.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Campaign:
    def __init__(self, args):
        self.args = args
        self.root = Path(args.campaign_root)
        self.task = self.root / SLUG
        self.arm = self.task / 'vanilla'
        self.ws = self.arm / 'workspace'
        self.devroot = self.arm / 'evaluations'
        self.control = self.root / 'vanilla_video_control'
        self.aspire = Path(args.aspire_root)
        self.stage0 = self.task / 'stage0'
        self.control.mkdir(parents=True, exist_ok=True)
        self.env = os.environ.copy()
        self.env.update(LIBERO_CONFIG_PATH=str(self.aspire/'.libero'), MUJOCO_GL='egl',
            PYOPENGL_PLATFORM='egl', EGL_PLATFORM='device', CUDA_VISIBLE_DEVICES=str(args.gpu),
            MUJOCO_EGL_DEVICE_ID=str(args.gpu), TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD='1',
            CAP_HARNESS_SAM3_URL='http://127.0.0.1:18114', CAP_HARNESS_PYROKI_URL='http://127.0.0.1:18116')
        self.env.pop('ASPIRE_SSH_PASSWORD', None)

    def status(self, phase, detail, **extra):
        row = dict(updated_at=datetime.now(timezone.utc).isoformat(), phase=phase,
            detail=detail, pid=os.getpid(), arm='vanilla', **extra)
        save(self.control/'live_status.json', row)
        save(self.root/'live_status.json', row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    def setup(self):
        marker = self.arm/'isolated_video_protocol.json'
        if self.arm.exists() and not marker.exists():
            archive = self.task/('vanilla_pre_isolation_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
            self.arm.rename(archive)
            print('Archived unfinished vanilla workspace:', archive, flush=True)
        (self.ws/'code').mkdir(parents=True, exist_ok=True)
        (self.ws/'docs').mkdir(exist_ok=True)
        self.devroot.mkdir(parents=True, exist_ok=True)
        for name in ('api-reference.md', 'run-artifacts.md'):
            shutil.copyfile(self.aspire/'docs'/name, self.ws/'docs'/name)
        for name in ('v00_initial.py', 'probe_prompts.py'):
            dst = self.ws/'code'/name
            if not dst.exists():shutil.copyfile(self.stage0/'code'/name, dst)
        if sha(self.ws/'code/v00_initial.py') != sha(self.stage0/'code/v00_initial.py'):
            raise RuntimeError('Shared Stage 0 source hash differs')
        shutil.copyfile(self.stage0/'task_analysis.md', self.ws/'task_analysis.md')
        if not (self.ws/'CHANGELOG.md').exists():
            (self.ws/'CHANGELOG.md').write_text('# Vanilla repair changelog\n', encoding='utf-8')
        save(marker, dict(stage0_enabled=True, stage0_reused_from=str(self.stage0),
            v00_sha256=sha(self.ws/'code/v00_initial.py'), shared_skill_library_enabled=False,
            filesystem_isolation='bubblewrap minimal root; writable workspace; read-only own development evidence',
            heldout_evidence_visible_to_agent=False, repair_rounds=6, dev_seeds=DEV, heldout_seeds=TEST,
            max_steps=2000, videos_required=list(CAMERAS), early_stop=False))

    def agent_home(self, name):
        target = self.control/'agent_homes'/name
        if not target.exists():
            source = Path('/data/ws/EAO/eao_contract_eval/.dsh_home')
            target.mkdir(parents=True, mode=0o700)
            for file in ('settings.yaml', '.credentials.yaml'):
                if (source/file).exists():
                    shutil.copyfile(source/file, target/file)
                    (target/file).chmod(0o600)
            shutil.copytree(source/'profiles/headless', target/'profiles/headless')
        return target

    def sandbox(self, home, command):
        cmd = ['/usr/bin/bwrap', '--die-with-parent', '--new-session', '--unshare-pid',
            '--unshare-ipc', '--unshare-uts', '--cap-drop', 'ALL', '--clearenv']
        for path in ('/usr', '/bin', '/lib', '/lib64', '/etc'):
            if Path(path).exists():cmd += ['--ro-bind', path, path]
        cmd += ['--proc', '/proc', '--dev', '/dev', '--tmpfs', '/tmp', '--dir', '/run',
            '--dir', '/home', '--dir', '/home/amax', '--ro-bind', '/home/amax/.npm-global', '/home/amax/.npm-global',
            '--bind', str(self.ws), '/workspace', '--ro-bind', str(self.ws/'docs'), '/workspace/docs',
            '--ro-bind', str(self.ws/'task_analysis.md'), '/workspace/task_analysis.md',
            '--ro-bind', str(self.devroot), '/evidence', '--bind', str(home), '/agent-home']
        # Ubuntu's /etc/resolv.conf points into /run, hidden in the minimal root.
        if Path('/run/systemd/resolve').is_dir():
            cmd += ['--dir', '/run/systemd', '--ro-bind', '/run/systemd/resolve', '/run/systemd/resolve']
        # Ubuntu's /etc/resolv.conf points into /run, hidden in the minimal root.
        if Path('/run/systemd/resolve').is_dir():
            cmd += ['--dir', '/run/systemd', '--ro-bind', '/run/systemd/resolve', '/run/systemd/resolve']
        for key,value in dict(HOME='/agent-home', DSH_HOME='/agent-home', LANG='C.UTF-8', TERM='dumb',
            XDG_CONFIG_HOME='/agent-home/xdg-config', XDG_CACHE_HOME='/agent-home/xdg-cache',
            XDG_DATA_HOME='/agent-home/xdg-data', PATH='/usr/bin:/bin:/home/amax/.npm-global/bin').items():
            cmd += ['--setenv', key, value]
        return cmd + ['--chdir', '/workspace', '--'] + command

    def preflight(self):
        self.status('vanilla_isolation_preflight', 'Verifying agent mount boundary and headless runtime')
        check = """from pathlib import Path
import os
for p in ['/data','/home/amax/ws','/root','/workspace/skills','/workspace/.claude','/evidence/heldout50_vanilla']:
 assert not Path(p).exists(),p
assert Path('/workspace/code/v00_initial.py').is_file()
try:
 Path('/evidence/.write_probe').write_text('bad')
except OSError:pass
else:raise AssertionError('Development evidence is writable')
print('ISOLATION_PASS: external experiments, skill library and heldout are absent; own evidence is read-only')
"""
        home = self.agent_home('preflight')
        result = subprocess.run(self.sandbox(home, ['/usr/bin/python3', '-c', check]),
            env=self.env, text=True, capture_output=True, timeout=30)
        print(result.stdout, result.stderr, flush=True)
        if result.returncode:raise RuntimeError('Filesystem isolation preflight failed')
        help_result = subprocess.run(self.sandbox(home, ['/home/amax/.npm-global/bin/dsh', '--profile', 'headless', '--help']),
            env=self.env, text=True, capture_output=True, timeout=90)
        (self.control/'sandbox_runtime_check.log').write_text(help_result.stdout+help_result.stderr, encoding='utf-8')
        if help_result.returncode:raise RuntimeError('Headless runtime failed in minimal sandbox; see runtime check log')
        save(self.control/'isolation_verification.json', dict(passed=True, checked_at=datetime.now(timezone.utc).isoformat(),
            external_paths_hidden=True, own_dev_evidence_readonly=True, heldout_hidden=True,
            all_agent_children_inherit_mount_namespace=True, dsh_home_fresh_no_old_sessions=True))

    def video_info(self, run_dir):
        info={}
        for camera in CAMERAS:
            path=run_dir/'media/videos'/(camera+'.mp4')
            if not path.is_file() or path.stat().st_size < 512:return None
            p=subprocess.run(['/usr/bin/ffprobe','-v','error','-select_streams','v:0',
                '-show_entries','stream=width,height,nb_frames:format=duration','-of','json',str(path)],
                text=True,capture_output=True,timeout=30)
            if p.returncode:return None
            data=json.loads(p.stdout)
            if not data.get('streams') or float(data.get('format',{}).get('duration',0))<=0:return None
            info[camera]=dict(path=str(path),bytes=path.stat().st_size,**data)
        return info

    def existing(self, folder, seed, program_sha):
        seed_dir=folder/f'{seed:04d}'
        if not seed_dir.is_dir():return None
        for run in sorted(seed_dir.iterdir(),reverse=True):
            if not (run/'outcome.json').is_file() or not (run/'source/program.py').is_file():continue
            if sha(run/'source/program.py')!=program_sha:continue
            videos=self.video_info(run)
            if videos:return run,videos
        return None

    def sweep(self, program, seeds, folder, phase):
        folder.mkdir(parents=True,exist_ok=True)
        program_sha=sha(program)
        valid={s:self.existing(folder,s,program_sha) for s in seeds}
        for attempt in range(2):
            pending=[s for s in seeds if valid[s] is None]
            if not pending:break
            for start in range(0,len(pending),15):
                chunk=pending[start:start+15]
                self.status(phase, 'Evaluating seeds with mandatory two-camera videos', seeds=chunk,
                    completed=len(seeds)-len(pending),total=len(seeds),program_sha256=program_sha)
                cmd=[str(self.aspire/'.venv-libero/bin/cap-harness'),'run-batch','--benchmark','libero-pro',
                    '--suite','libero_10_swap','--task-id','3','--seeds',*[str(s) for s in chunk],
                    '--program',str(program),'--output-root',str(folder),'--flat-run-dir','--init-mode','seeded',
                    '--max-steps','2000','--camera-width','800','--camera-height','512','--workers',str(min(4,len(chunk))),
                    '--recycle-after','8','--log-dir',str(folder/'logs'),'--results-jsonl',str(folder/'results.jsonl'),
                    '--summary',str(folder/'batch.json')]
                proc=subprocess.Popen(cmd,cwd=self.aspire,env=self.env,start_new_session=True)
                try:proc.wait(timeout=2400)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:proc.wait(timeout=30)
                    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                for seed in chunk:valid[seed]=self.existing(folder,seed,program_sha)
        missing=[s for s in seeds if valid[s] is None]
        if missing:raise RuntimeError(f'Missing outcomes or valid two-camera videos in {phase}: {missing}')
        rows={}
        for seed,(run,videos) in valid.items():
            outcome=json.loads((run/'outcome.json').read_text())
            rows[str(seed)]=dict(seed=seed,run_dir=str(run),videos=videos,
                **{k:outcome[k] for k in ['task_success','program_ok','steps_executed','termination_reason']})
        result=dict(program=str(program),program_sha256=program_sha,total_seeds=len(seeds),
            passes=sum(bool(v['task_success']) for v in rows.values()),
            program_ok_count=sum(bool(v['program_ok']) for v in rows.values()),
            video_complete_seeds=len(rows),expected_camera_videos=len(rows)*len(CAMERAS),results=rows)
        result['pass_rate']=result['passes']/len(seeds)
        save(folder/'sweep_summary.json',result)
        print('VIDEO_VERIFIED',phase,len(rows),'seeds',len(rows)*2,'videos', 'passes',result['passes'],flush=True)
        return result

    def codegen(self, version, best, history):
        target=self.ws/'code'/(version+'_repair.py')
        lines='\n'.join(f"{v['version']}: {v['passes']}/15, program_ok={v['program_ok_count']}/15, "
            f"code=/workspace/code/{Path(v['program']).name}, evidence=/evidence/dev_{v['version']}" for v in history['versions'])
        prompt=(f'你是 ASPIRE 原生方法的程序修复开发者，Round 3，第 {version} 轮，共六轮。\n'
            '任务 libero-pro/libero_10_swap/task_3: put the black bowl in the bottom drawer of the cabinet and close it。\n'
            '已启用并沿用共享 Stage 0。严格禁用技能库，不提供契约或因果归因辅助。\n'
            '可读文件只有 /workspace 中的本实验代码、Stage 0 分析和公开文档，以及 /evidence 中本组已经完成的开发种子 51..65 轨迹。\n'
            '不得尝试访问其他文件夹、其他方法或旧实验的代码、执行轨迹、日志、结果、测试种子或任何技能库；不得创建子 agent 或启动仿真。\n'
            '公开文档 /workspace/docs/api-reference.md 和 /workspace/docs/run-artifacts.md；Stage 0 分析 /workspace/task_analysis.md。\n'
            f'开发集历史：\n{lines}\n当前最佳程序 /workspace/code/{Path(best["program"]).name}。\n'
            '按失败模式分析自己的开发轨迹、视频与关键帧，写完整的下一版程序，保持非特权运行时感知、禁止种子特化。\n'
            f'必须写到 /workspace/code/{target.name}，并向 /workspace/CHANGELOG.md 追加变更记录。\n'
            f'{SANDBOX_RULES_REMINDER}\n写完并完成静态自查后立即结束。')
        started=time.monotonic()
        for attempt in range(1,3):
            home=self.agent_home(f'{version}_attempt{attempt}')
            self.status('vanilla_'+version+'_codegen','Generating vanilla candidate inside verified filesystem sandbox',round=version,attempt=attempt)
            (self.control/(version+f'_prompt_{attempt}.txt')).write_text(prompt,encoding='utf-8')
            cmd=self.sandbox(home,['/home/amax/.npm-global/bin/dsh','--profile','headless',prompt])
            with (self.control/(version+f'_agent_{attempt}.log')).open('w',encoding='utf-8') as log:
                proc=subprocess.Popen(cmd,env=self.env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                try:proc.wait(timeout=1800 if attempt==1 else 420)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:proc.wait(timeout=30)
                    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            if target.is_file():
                ok,issues=audit_long_program(target.read_text(encoding='utf-8'),self.aspire)
                if ok:return target,round(time.monotonic()-started,1)
            else:issues=['Expected candidate file was not written']
            prompt=f'修正 /workspace/code/{target.name} 的静态审计错误：{issues}。只允许本工作区，禁技能库，不得运行仿真或创建子 agent。保存修复后的完整文件后立即结束。\n'+SANDBOX_RULES_REMINDER
        raise RuntimeError(f'{version} candidate failed audit after isolated retry: {issues}')

    def run(self, preflight_only=False):
        self.setup();self.preflight()
        if preflight_only:return
        snapshot=self.aspire/'.claude/skills/iterative-debugging/scripts/scene_snapshot.py'
        self.sweep(snapshot,[51],self.devroot/'stage0_snapshot','vanilla_stage0_snapshot')
        self.sweep(self.ws/'code/probe_prompts.py',[51],self.devroot/'stage0_probe','vanilla_stage0_probe')
        initial=self.sweep(self.ws/'code/v00_initial.py',DEV,self.devroot/'dev_v00','vanilla_dev_v00')
        history_path=self.arm/'training_history.json'
        history=json.loads(history_path.read_text()) if history_path.exists() else dict(arm='vanilla',max_rounds=6,versions=[])
        if not history['versions']:
            history['versions'].append(dict(version='v00',program=str(self.ws/'code/v00_initial.py'),
                program_sha256=initial['program_sha256'],passes=initial['passes'],pass_rate=initial['pass_rate'],
                program_ok_count=initial['program_ok_count'],codegen_wall_s=0,audit_pass=True,
                sweep_dir=str(self.devroot/'dev_v00'),video_complete_seeds=15))
            save(history_path,history)
        for idx in range(1,7):
            version=f'v{idx:02d}'
            if any(v['version']==version for v in history['versions']):continue
            best=max(history['versions'],key=lambda v:(v['passes'],v['program_ok_count']))
            program,elapsed=self.codegen(version,best,history)
            sw=self.sweep(program,DEV,self.devroot/('dev_'+version),'vanilla_dev_'+version)
            history['versions'].append(dict(version=version,program=str(program),program_sha256=sw['program_sha256'],
                passes=sw['passes'],pass_rate=sw['pass_rate'],program_ok_count=sw['program_ok_count'],
                codegen_wall_s=elapsed,audit_pass=True,sweep_dir=str(self.devroot/('dev_'+version)),video_complete_seeds=15))
            save(history_path,history)
        selected=max(history['versions'],key=lambda v:(v['passes'],v['program_ok_count']))
        shutil.copyfile(selected['program'],self.arm/'fix_code.py')
        history.update(selected_version=selected['version'],selected_sha256=selected['program_sha256'],
            selected_dev_passes=selected['passes'],total_repair_codegen_s=round(sum(v['codegen_wall_s'] for v in history['versions']),1))
        save(history_path,history)
        test=self.sweep(self.arm/'fix_code.py',TEST,self.task/'heldout50_vanilla','vanilla_heldout50')
        summary_path=self.root/'round3_summary.json'
        summary=json.loads(summary_path.read_text())
        summary['vanilla']=dict(selected_version=selected['version'],repair_codegen_s=history['total_repair_codegen_s'],
            dev_progression=[f"{v['version']}:{v['passes']}/15" for v in history['versions']],dev_passes=selected['passes'],
            test_passes=test['passes'],dev_15=f"{selected['passes']}/15 ({selected['passes']/15:.1%})",
            test_50=f"{test['passes']}/50 ({test['passes']/50:.1%})",filesystem_isolation_verified=True,
            development_video_seeds=105,heldout_video_seeds=50,stage0_probe_video_seeds=2,
            total_camera_videos=314,early_stop=False)
        save(summary_path,summary)
        self.status('complete','Six vanilla repair rounds and 50-seed test completed; all seed videos verified',vanilla=summary['vanilla'])


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--campaign-root',default='/data/ws/EAO/eao_contract_eval/round3_campaigns/libero10_t3_6rounds')
    p.add_argument('--aspire-root',default='/home/amax/ws/EAO/ASPIRE')
    p.add_argument('--gpu',type=int,default=3)
    p.add_argument('--preflight-only',action='store_true')
    args=p.parse_args()
    c=Campaign(args)
    with (c.control/'campaign.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        save(c.control/'process.json',dict(pid=os.getpid(),started_at=datetime.now(timezone.utc).isoformat()))
        try:c.run(args.preflight_only)
        except Exception as exc:
            c.status('failed',str(exc));raise


if __name__=='__main__':main()
