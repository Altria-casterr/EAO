"""Isolated task-local learning: fresh Stage 0 -> ours -> ASPIRE, videos mandatory."""
from __future__ import annotations

import argparse
import ast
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
from step1_real_eval.core.llm_backends import LLMBackend
from step2_long_horizon.core.long_causal_attributor import QuantitativeCausalAttributor
from step2_long_horizon.run_round2_campaign import audit_long_program
from step2_long_horizon.run_round3_vanilla_isolated_video import Campaign as VideoHelpers, save, sha

DEV = list(range(51, 66))
TEST = list(range(1, 51))
SUITE = 'libero_10_swap'
TASK_ID = 5
SLUG = 'libero_long_t5_study_scene1_book_back_compartment'
LANGUAGE = 'pick up the book and place it in the back compartment of the caddy'
RULES = """共同执行约束（两组相同）：
- 只读当前 /workspace 和 /evidence；禁止读取外部任务、其他方法、预置技能、examples、测试轨迹，禁止创建子 agent、启动仿真或获取外部解法。
- /workspace/skill-library 初始为空。可将本任务本组开发过程发现的经验写入其中，并在后续轮次复用；每条记录必须包含来源版本、开发种子、观察证据，待验证的假设应标记未验证。不得导入其他任务经验。
- 初始场景和全部目标几何只能从运行时公开感知推导；不得硬编码本次快照的世界坐标、像素、物体尺寸或 seed 分支，不得读 sim/inner、BDDL/XML/URDF、原生奖励和成功判据。
- 代码在受限 CaP 解释器内运行：不允许 import、class、with、global、nonlocal、del；任何标识符/属性不得以下划线开头；不可用 RuntimeError/getattr/setattr/hasattr/isinstance/type/open/eval/exec；用 Exception/ValueError、具名循环变量和 try/except。
- 只用公开 API 与 Pose/MotionStrategy/ArmCommand/RobotAction/Trajectory/SynchronizedTrajectory 构造器；顶层 result = report。
- 若使用低层 step：ArmCommand 必须显式设 embodiment=get_robot_state().embodiment（可先存入变量），逐次检查返回 .ok 并记录 error；不得吞掉控制错误。
- 本轮只能写一个完整候选程序，不能自行评测。测试前会冻结程序与技能库，测试中不能改动。
"""


class IsolatedDiagnostics(LLMBackend):
    """Only supplied text and exact authorized image files reach diagnostic agents."""
    backend_name = 'dsh_headless:task5-isolated'
    is_real_model = True

    def __init__(self, campaign):
        super().__init__(cache_dir=campaign.root/'ours'/'diagnostic_cache')
        self.campaign = campaign
        self.counter = 0

    def _invoke_raw(self, *, system_prompt, user_prompt, images):
        self.counter += 1
        taskdir = self.campaign.control/'diagnostic_jobs'/f'{self.counter:05d}'
        taskdir.mkdir(parents=True, exist_ok=True)
        mounts = []
        image_lines = []
        for index, path in enumerate(images):
            target = f'/inputs/frame_{index}.png'
            mounts += ['--ro-bind', str(path.resolve()), target]
            image_lines.append(target)
        vision = ('仅允许用 read_image 查看这些授权图像：' + ', '.join(image_lines)) if image_lines else '这是纯文本判断，不得使用文件读取或 shell 工具。'
        prompt = (system_prompt+'\n'+user_prompt+'\n'+vision+
            '\n禁止读取其他文件、访问其他任务、创建子 agent 或运行仿真。最终仅输出严格 JSON。')
        save(taskdir/'request.json', dict(system_prompt=system_prompt,user_prompt=user_prompt,images=[str(p) for p in images]))
        last = ''
        for attempt in range(2):
            home = self.campaign.agent_home(f'diagnostic_{self.counter:05d}_{attempt}')
            command = self.campaign.minimal_root(home) + ['--dir','/inputs'] + mounts
            command += ['--ro-bind',str(taskdir),'/job','--chdir','/job','--',self.campaign.dsh,'--profile','headless',prompt]
            try:
                result = self.campaign.execute_agent(command, taskdir/f'agent_{attempt}.log', 420)
                from step1_real_eval.core.llm_backends import extract_json_payload
                extract_json_payload(result)
                return result
            except Exception as exc:
                last = str(exc)
        raise RuntimeError('Isolated diagnostic model failed: '+last)


class Campaign(VideoHelpers):
    def __init__(self, args):
        self.args = args
        self.root = Path(args.campaign_root)
        self.control = self.root/'control'
        self.aspire = Path(args.aspire_root)
        self.dsh = '/home/amax/.npm-global/bin/dsh'
        self.stage0 = self.root/'stage0'
        self.control.mkdir(parents=True,exist_ok=True)
        self.arm_name = 'stage0'
        self.env = os.environ.copy()
        self.env.update(LIBERO_CONFIG_PATH=str(self.aspire/'.libero'),MUJOCO_GL='egl',
            PYOPENGL_PLATFORM='egl',EGL_PLATFORM='device',CUDA_VISIBLE_DEVICES=str(args.gpu),
            MUJOCO_EGL_DEVICE_ID=str(args.gpu),TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD='1',
            CAP_HARNESS_SAM3_URL='http://127.0.0.1:18114',CAP_HARNESS_PYROKI_URL='http://127.0.0.1:18116')
        self.env.pop('ASPIRE_SSH_PASSWORD',None)
        self.switch_arm('stage0')

    def status(self,phase,detail,**extra):
        row=dict(updated_at=datetime.now(timezone.utc).isoformat(),phase=phase,detail=detail,
            pid=os.getpid(),arm=self.arm_name,**extra)
        save(self.root/'live_status.json',row)
        with (self.control/'events.jsonl').open('a',encoding='utf-8') as file:
            file.write(json.dumps(row,ensure_ascii=False)+'\n')
        print(json.dumps(row,ensure_ascii=False),flush=True)

    def switch_arm(self,name):
        self.arm_name=name
        self.arm=self.root/name
        self.ws=self.arm/'workspace'
        self.devroot=self.arm/'evaluations'
        for path in [self.ws/'code',self.ws/'docs',self.ws/'skill-library',self.devroot]:
            path.mkdir(parents=True,exist_ok=True)
        for name in ['api-reference.md','run-artifacts.md']:
            target=self.ws/'docs'/name
            if not target.exists():shutil.copyfile(self.aspire/'docs'/name,target)
        changelog=self.ws/'CHANGELOG.md'
        if not changelog.exists():changelog.write_text('# Task-local change log\n',encoding='utf-8')

    def minimal_root(self,home):
        command=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-pid','--unshare-ipc',
            '--unshare-uts','--cap-drop','ALL','--clearenv']
        for path in ['/usr','/bin','/lib','/lib64','/etc']:
            if Path(path).exists():command += ['--ro-bind',path,path]
        command += ['--proc','/proc','--dev','/dev','--tmpfs','/tmp','--dir','/run',
            '--dir','/home','--dir','/home/amax','--ro-bind','/home/amax/.npm-global','/home/amax/.npm-global',
            '--bind',str(home),'/agent-home']
        if Path('/run/systemd/resolve').is_dir():
            command += ['--dir','/run/systemd','--ro-bind','/run/systemd/resolve','/run/systemd/resolve']
        for key,value in dict(HOME='/agent-home',DSH_HOME='/agent-home',LANG='C.UTF-8',TERM='dumb',
            XDG_CONFIG_HOME='/agent-home/xdg-config',XDG_CACHE_HOME='/agent-home/xdg-cache',
            XDG_DATA_HOME='/agent-home/xdg-data',PATH='/usr/bin:/bin:/home/amax/.npm-global/bin').items():
            command += ['--setenv',key,value]
        return command

    def sandbox(self,home,command):
        return self.minimal_root(home)+['--bind',str(self.ws),'/workspace',
            '--ro-bind',str(self.ws/'docs'),'/workspace/docs','--ro-bind',str(self.devroot),'/evidence',
            '--chdir','/workspace','--']+command

    def execute_agent(self,command,logfile,timeout):
        with logfile.open('w',encoding='utf-8') as log:
            process=subprocess.Popen(command,env=self.env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                try:process.wait(timeout=15)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
                raise RuntimeError(f'Agent timeout after {timeout}s; see {logfile}')
        value=logfile.read_text(encoding='utf-8',errors='replace')
        if process.returncode:raise RuntimeError(f'Agent exit {process.returncode}; see {logfile}; tail={value[-500:]}')
        return value

    def preflight_isolation(self):
        check="""from pathlib import Path
for p in ['/data','/home/amax/ws','/workspace/.claude','/workspace/.agents','/evidence/heldout50']:
 assert not Path(p).exists(),p
assert Path('/workspace/skill-library').is_dir()
assert not list(Path('/workspace/skill-library').iterdir())
Path('/workspace/skill-library/.writable_probe').write_text('task-local-only')
Path('/workspace/skill-library/.writable_probe').unlink()
try:Path('/evidence/.write_probe').write_text('bad')
except OSError:pass
else:raise AssertionError('evidence writable')
print('ISOLATION_PASS')
"""
        home=self.agent_home(self.arm_name+'_preflight')
        result=subprocess.run(self.sandbox(home,['/usr/bin/python3','-c',check]),env=self.env,text=True,capture_output=True,timeout=30)
        if result.returncode:raise RuntimeError('Isolation failed: '+result.stdout+result.stderr)
        save(self.arm/'isolation_verification.json',dict(passed=True,empty_initial_skill_library=True,
            writable_task_local_library=True,external_paths_hidden=True,own_development_readonly=True,
            heldout_hidden=True,agent_home_fresh=True,checked_at=datetime.now(timezone.utc).isoformat()))
        self.status('isolation_passed','Empty task-local library writable; external task folders and test evidence hidden')

    def validate_program(self,path):
        if not path.is_file():return False,['Expected program file was not written']
        code=path.read_text(encoding='utf-8')
        ok,issues=audit_long_program(code,self.aspire)
        try:
            for node in ast.walk(ast.parse(code)):
                if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='ArmCommand':
                    if not any(k.arg=='embodiment' for k in node.keywords):
                        issues.append(f'ArmCommand line {node.lineno} lacks explicit embodiment')
        except SyntaxError:pass
        return ok and not issues,issues

    def generate(self,label,instructions,target,timeout=1800):
        job=self.control/'agents'/self.arm_name/label
        job.mkdir(parents=True,exist_ok=True)
        prompt=instructions+'\n'+RULES+'\n写完文件并完成静态自查后立即结束。'
        started=time.monotonic()
        for attempt in range(2):
            (job/f'prompt_{attempt}.txt').write_text(prompt,encoding='utf-8')
            self.status('codegen_'+label,'Generating one candidate using own task-local development evidence',attempt=attempt)
            home=self.agent_home(self.arm_name+'_'+label+'_'+str(attempt))
            try:self.execute_agent(self.sandbox(home,[self.dsh,'--profile','headless',prompt]),job/f'agent_{attempt}.log',timeout if attempt==0 else 600)
            except RuntimeError:
                if not target.is_file():raise
            ok,issues=self.validate_program(target)
            if ok:return round(time.monotonic()-started,1)
            prompt=(instructions+'\n'+RULES+f'\n上一尝试静态审计失败：{issues}。修复并保存完整程序到 /workspace/code/{target.name}。')
        raise RuntimeError(f'Candidate {label} failed static audit: {issues}')

    def sweep(self,program,seeds,folder,phase):
        folder.mkdir(parents=True,exist_ok=True)
        program_sha=sha(program)
        valid={s:self.existing(folder,s,program_sha) for s in seeds}
        for attempt in range(2):
            pending=[s for s in seeds if valid[s] is None]
            if not pending:break
            self.status(phase,'Evaluating with mandatory videos from both cameras',
                program_sha256=program_sha,pending_seeds=pending,total_seeds=len(seeds),attempt=attempt)
            command=[str(self.aspire/'.venv-libero/bin/cap-harness'),'run-batch','--benchmark','libero-pro',
                '--suite',SUITE,'--task-id',str(TASK_ID),'--seeds',*[str(s) for s in pending],
                '--program',str(program),'--output-root',str(folder),'--flat-run-dir','--init-mode','seeded',
                '--max-steps',str(self.args.max_steps),'--camera-width','800','--camera-height','512',
                '--workers',str(self.args.workers),'--recycle-after','5','--log-dir',str(folder/'logs'),
                '--results-jsonl',str(folder/'results.jsonl'),'--summary',str(folder/'batch.json')]
            with (folder/f'batch_attempt{attempt}.log').open('w',encoding='utf-8') as log:
                process=subprocess.Popen(command,cwd=self.aspire,env=self.env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                deadline=time.monotonic()+max(3600,len(pending)*360)
                while process.poll() is None:
                    if time.monotonic()>deadline:
                        os.killpg(process.pid,signal.SIGTERM)
                        try:process.wait(timeout=20)
                        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
                        break
                    time.sleep(5)
                    completed=sum(1 for s in seeds if (folder/f'{s:04d}').is_dir() and any((folder/f'{s:04d}').glob('*/outcome.json')))
                    if getattr(self,'_last_progress',None)!=(phase,completed):
                        self.status(phase,'Evaluation progress; videos verified at sweep completion',completed=completed,total_seeds=len(seeds))
                        self._last_progress=(phase,completed)
            valid={s:self.existing(folder,s,program_sha) for s in seeds}
        missing=[s for s in seeds if valid[s] is None]
        if missing:raise RuntimeError(f'Outcomes or valid two-camera videos missing: {phase}: {missing}')
        rows={}
        for seed,(run,videos) in valid.items():
            outcome=json.loads((run/'outcome.json').read_text())
            rows[str(seed)]=dict(seed=seed,run_dir=str(run),videos=videos,
                **{k:outcome[k] for k in ['task_success','program_ok','steps_executed','termination_reason']})
        result=dict(program=str(program),program_sha256=program_sha,total_seeds=len(seeds),
            passes=sum(bool(v['task_success']) for v in rows.values()),
            program_ok_count=sum(bool(v['program_ok']) for v in rows.values()),
            video_complete_seeds=len(rows),expected_camera_videos=len(rows)*2,results=rows,
            seed_dirs={str(s):row['run_dir'] for s,row in ((int(k),v) for k,v in rows.items())})
        result['pass_rate']=result['passes']/len(seeds)
        save(folder/'sweep_summary.json',result)
        self.status(phase+'_complete','All outcomes and both camera videos verified',passes=result['passes'],total_seeds=len(seeds))
        return result

    def initialize(self):
        protocol=self.root/'protocol.json'
        if not protocol.exists():
            save(protocol,dict(task=SLUG,benchmark='libero-pro',suite=SUITE,task_id=TASK_ID,language=LANGUAGE,
                created_at=datetime.now(timezone.utc).isoformat(),dev_seeds=DEV,test_seeds=TEST,
                repair_rounds=6,versions=['v00']+[f'v{i:02d}' for i in range(1,7)],early_stop=False,
                stage0_enabled=True,stage0_fresh=True,stage0_shared_between_arms=True,
                method_order=['ours','vanilla'],preloaded_skill_library_enabled=False,
                task_local_skill_learning_enabled=True,cross_task_transfer=False,cross_arm_transfer=False,
                heldout_visible_to_agents=False,heldout_only_after_freeze=True,
                candidate_count_per_round=1,evolutionary_search=False,
                video_cameras=['agentview','robot0_eye_in_hand'],videos_required_for_every_seed=True,
                max_steps=self.args.max_steps,gpu=self.args.gpu,workers=self.args.workers,
                primary_providers=['sam3:18114','pyroki:18116'],
                vanilla_selection='official dev successes, program_ok, newest version as final tie-break',
                ours_selection='existing robust score, official dev successes, program_ok, newest version tie-break',
                expected_evaluated_episodes=297,expected_camera_videos=594,
                total_excludes_infrastructure_retries=True,
                runner_sha256=sha(Path(__file__))))
            self.preflight_isolation()
        elif json.loads(protocol.read_text())['runner_sha256']!=sha(Path(__file__)):
            raise RuntimeError('Runner changed after protocol creation; do not silently resume a changed experiment')
        self.status('preflight_ready','Fresh task protocol fixed; no prior task policy or skill library loaded')

    def run_stage0(self):
        self.switch_arm('stage0')
        snapshot=self.ws/'code/scene_snapshot.py'
        if not snapshot.exists():shutil.copyfile(self.aspire/'.claude/skills/iterative-debugging/scripts/scene_snapshot.py',snapshot)
        self.sweep(snapshot,[51],self.devroot/'snapshot','stage0_snapshot')
        probe=self.ws/'code/probe_prompts.py'
        if not probe.exists():
            self.generate('stage0_probe',
                f'任务：{LANGUAGE}。读取 /evidence/snapshot 的权威任务语言、初始相机图像和报告。'
                '仅做公开感知探测，不执行抓取。针对书、收纳架及后侧隔间测试多个 SAM3 提示词，'
                '记录候选得分、掩码、三维范围；参考 /workspace/code/scene_snapshot.py。'
                '末尾调用一次 open_gripper() 以记录初始关键帧与视频，保存完整探针 /workspace/code/probe_prompts.py。',probe,900)
        self.sweep(probe,[51],self.devroot/'probe','stage0_probe')
        initial=self.ws/'code/v00_initial.py'
        if not initial.exists():
            self.generate('stage0_initial',
                f'任务：{LANGUAGE}。读取 /evidence/snapshot 与 /evidence/probe 的图像和公开感知结果。'
                '从当前场景生成初始策略；不要调用其他任务解法，使用公开感知和默认 PyRoKi 运动接口。'
                '输出 /workspace/task_analysis.md（实际任务、对象、目标隔间、遮挡、不确定性）以及 '
                '/workspace/code/v00_initial.py（完整执行程序）。Stage 0 不写入技能库，发现记录在场景分析中。',initial,1800)
        return self.sweep(initial,DEV,self.devroot/'dev_v00','stage0_dev_v00')

    def skill_snapshot(self,dest):
        src=self.ws/'skill-library'
        if dest.exists():return
        shutil.copytree(src,dest)
        save(dest.parent/(dest.name+'_manifest.json'),
            {str(p.relative_to(src)):sha(p) for p in sorted(src.rglob('*')) if p.is_file()})

    def diagnose(self,version,sweep,attributor):
        target=self.arm/f'contract_brief_{version}.json'
        if target.exists():return json.loads(target.read_text())
        self.status('diagnose_'+version,'Evaluating our stage contracts using isolated diagnostic agents')
        brief=attributor.summarize_15seed_sweep(version_name=version,
            seed_run_dirs={int(s):Path(row['run_dir']) for s,row in sweep['results'].items()})
        save(target,brief)
        return brief

    def run_arm(self,name,baseline):
        self.switch_arm(name)
        source=self.stage0/'workspace'
        initial=self.ws/'code/v00_initial.py'
        if not initial.exists():
            if any((self.ws/'skill-library').iterdir()):raise RuntimeError('Arm skill library was not initially empty')
            self.preflight_isolation()
            shutil.copyfile(source/'code/v00_initial.py',initial)
            shutil.copyfile(source/'task_analysis.md',self.ws/'task_analysis.md')
            # Copy only the common baseline development evidence; no other arm paths are mounted.
            # Absolute symlinks would point outside the agent's mount namespace.
            # Hard links preserve the shared baseline without duplicating video storage.
            shutil.copytree(self.stage0/'evaluations/dev_v00',self.devroot/'dev_v00',copy_function=os.link)
        if sha(initial)!=baseline['program_sha256']:raise RuntimeError('Common initial policy hash differs')
        hp=self.arm/'training_history.json'
        history=json.loads(hp.read_text()) if hp.exists() else dict(arm=name,versions=[])
        attributor=QuantitativeCausalAttributor(backend=IsolatedDiagnostics(self)) if name=='ours' else None

        def entry(version,program,sweep,seconds):
            row=dict(version=version,program=str(program),program_sha256=sha(program),passes=sweep['passes'],
                pass_rate=sweep['pass_rate'],program_ok_count=sweep['program_ok_count'],
                codegen_wall_s=seconds,sweep_dir=str(self.devroot/('dev_'+version)),video_complete_seeds=15)
            if attributor:
                brief=self.diagnose(version,sweep,attributor)
                row.update(robust_selection_score=brief['robust_selection_score'],
                    mean_sat_stage_ratio=brief['mean_sat_stage_ratio'],mean_max_deviation=brief['mean_max_deviation'],
                    fragile_passes_count=len(brief['fragile_passes']))
            return row

        if not history['versions']:
            history['versions'].append(entry('v00',initial,baseline,0))
            self.skill_snapshot(self.arm/'skill_snapshots/v00')
            save(hp,history)

        def ranking(row):
            base=(row['passes'],row['program_ok_count'],int(row['version'][1:]))
            return (row['robust_selection_score'],)+base if name=='ours' else base

        for index in range(1,7):
            version=f'v{index:02d}'
            if any(v['version']==version for v in history['versions']):continue
            best=max(history['versions'],key=ranking)
            lines='\n'.join(f"{v['version']}: task_success={v['passes']}/15, program_ok={v['program_ok_count']}/15; code=/workspace/code/{Path(v['program']).name}; evidence=/evidence/dev_{v['version']}" for v in history['versions'])
            extra=''
            if attributor:
                briefs=[]
                for tag in dict.fromkeys([best['version'],history['versions'][-1]['version']]):
                    briefs.append(json.loads((self.arm/f'contract_brief_{tag}.json').read_text()))
                save(self.ws/'diagnostic.json',briefs)
                extra='读取 /workspace/diagnostic.json 中本组最佳和上一轮候选的双契约诊断。优先处理多种子共性问题，核验实测证据，保留已有效子目标。诊断可能误报，不应将其当作官方成功判据。'
            candidate=self.ws/'code'/(version+'_repair.py')
            seconds=self.generate(version,
                f'你是本任务 {name} 组的程序开发者，这是第 {index}/6 轮修复。任务：{LANGUAGE}。\n'
                '公开文档在 /workspace/docs；场景分析在 /workspace/task_analysis.md；本任务经验在 /workspace/skill-library 和 CHANGELOG.md。\n'
                f'全部开发集历史：\n{lines}\n当前选定基线：/workspace/code/{Path(best["program"]).name}。\n'
                '允许吸收本组所有历史版本的成功和失败经验；分析开发种子 51..65 的轨迹、视频或关键帧，修复共性失败。\n'
                +extra+f'\n输出完整程序 /workspace/code/{candidate.name}，追加 CHANGELOG.md；更新本任务技能库，注明来源版本和种子，区分已观察证据与待验证方案。',candidate)
            sweep=self.sweep(candidate,DEV,self.devroot/('dev_'+version),name+'_dev_'+version)
            history['versions'].append(entry(version,candidate,sweep,seconds))
            self.skill_snapshot(self.arm/'skill_snapshots'/version)
            save(hp,history)
        best=max(history['versions'],key=ranking)
        frozen=self.arm/'frozen'
        frozen.mkdir(exist_ok=True)
        selected=frozen/'fix_code.py'
        if not selected.exists():shutil.copyfile(best['program'],selected)
        if sha(selected)!=best['program_sha256']:raise RuntimeError('Frozen selected code hash mismatch')
        self.skill_snapshot(frozen/'skill-library')
        frozen_hashes={str(p.relative_to(frozen)):sha(p) for p in frozen.rglob('*') if p.is_file()}
        save(self.arm/'freeze_manifest.json',dict(selected_version=best['version'],files=frozen_hashes,
            freeze_time=datetime.now(timezone.utc).isoformat(),heldout_updates_allowed=False))
        history.update(selected_version=best['version'],selected_sha256=best['program_sha256'])
        save(hp,history)
        test=self.sweep(selected,TEST,self.arm/'heldout50',name+'_heldout50')
        if frozen_hashes!={str(p.relative_to(frozen)):sha(p) for p in frozen.rglob('*') if p.is_file()}:
            raise RuntimeError('Frozen artifacts changed during heldout evaluation')
        summary=dict(arm=name,selected_version=best['version'],dev_passes=best['passes'],dev_total=15,
            test_passes=test['passes'],test_total=50,test_program_ok=test['program_ok_count'],
            own_dev_camera_videos=6*15*2,shared_v00_camera_videos=30,test_camera_videos=100,
            heldout_frozen_hashes_verified=True)
        save(self.arm/'arm_summary.json',summary)
        self.status(name+'_complete','Six repairs and frozen 50-seed evaluation complete; all videos verified',summary=summary)
        return summary

    def run(self):
        self.initialize()
        baseline=self.run_stage0()
        ours=self.run_arm('ours',baseline)
        vanilla=self.run_arm('vanilla',baseline)
        summary=dict(task=SLUG,ours=ours,vanilla=vanilla,shared_stage0_dev_passes=baseline['passes'],
            expected_camera_videos=594,complete=True)
        save(self.root/'campaign_summary.json',summary)
        self.status('complete','Both methods completed with isolated task-local learning and all videos',summary=summary)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--campaign-root',required=True)
    parser.add_argument('--aspire-root',default='/home/amax/ws/EAO/ASPIRE')
    parser.add_argument('--gpu',type=int,default=2)
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--max-steps',type=int,default=2000)
    args=parser.parse_args()
    campaign=Campaign(args)
    with (campaign.control/'campaign.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        save(campaign.control/'process.json',dict(pid=os.getpid(),started_at=datetime.now(timezone.utc).isoformat()))
        try:campaign.run()
        except Exception as exc:
            campaign.status('failed',str(exc));raise


if __name__=='__main__':main()
