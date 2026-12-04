"""8-development/25-test BEHAVIOR radio campaign, eight repairs per method, native BDDL success.

Whole-program development and frozen-program testing, matching the preceding
controlled comparison. This is distinct from the upstream per-test agentic protocol.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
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
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from step2_long_horizon.run_libero_long_task5_campaign import Campaign as BaseCampaign, IsolatedDiagnostics, save, sha
from step2_long_horizon.core.behavior_contracts import BehaviorAttributor
from step2_long_horizon.core import calibrated_contracts
from step2_long_horizon.run_libero_long_task5_campaign import RULES

DEV = list(range(26, 34))
TEST = list(range(1, 26))
CAMERAS = ('head', 'left_wrist', 'right_wrist')
LANGUAGE = 'turn on the radio'
ROUNDS = 8

HARDWARE_DOC = """# Public BEHAVIOR robot/API contract
Task: turn on the radio. Completion requires the BEHAVIOR native task goal; picking up or lifting the radio is not task completion.
Interact physically using public robot APIs. Never directly set object states or call simulator internals.
The robot is R1 Pro: primary = left arm, secondary = right arm, with a torso and a mobile base.
Use the actual state.embodiment in low-level ArmCommand. All target poses and point clouds
use state.base_frame (odom). Odom stays fixed after base motion; do not re-express stored points
as though the frame moved with the base. Camera names: head, left_wrist, right_wrist.
Both arms use normalized gripper positions; measure and verify the actual held-object state.
The default motion strategy is in-process cuRobo for IK and collision-aware pose planning.
PyRoKi is not a registered BEHAVIOR solver. The shared HTTP cuRobo service is not used.
Navigation/torso public APIs are under behavior.*, as documented in api-reference.md.
Use documented arguments and return fields, inspect typed failures, and record actual outcomes.
A missing or occluded visual target is unknown, not proof of a completed grasp.
The simulator may report task termination during an action. Stop cleanly on terminated results.
Every attempt runs from a fresh task-instance reset. The policy cannot access files or simulator internals.
"""


class BehaviorDiagnostics(IsolatedDiagnostics):
    backend_name = 'dsh_headless:behavior-radio-isolated'

    def __init__(self, campaign):
        super().__init__(campaign)
        jobs = campaign.control/'diagnostic_jobs'
        self.counter = max([int(p.name) for p in jobs.iterdir() if p.is_dir() and p.name.isdigit()] or [0]) if jobs.exists() else 0


class Campaign(BaseCampaign):
    def __init__(self, args):
        self._status_lock = threading.RLock()
        super().__init__(args)
        self.gpus = [int(x) for x in args.gpus.split(',')]
        self.runtime = Path(args.runtime)
        self.data = Path(args.data_root)
        for name in ['LIBERO_CONFIG_PATH', 'MUJOCO_GL', 'PYOPENGL_PLATFORM', 'EGL_PLATFORM', 'MUJOCO_EGL_DEVICE_ID', 'TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD', 'CAP_HARNESS_PYROKI_URL']:
            self.env.pop(name, None)
        self.env.update(PYTHONPATH=str(self.aspire/'src'), PYTHONNOUSERSITE='1',
            CUDA_HOME='/usr/local/cuda-12.8',
            LD_LIBRARY_PATH='/usr/local/cuda-12.8/lib64:'+self.env.get('LD_LIBRARY_PATH',''),
            LD_PRELOAD=str(self.runtime/'lib/libstdc++.so.6'),
            VK_ICD_FILENAMES='/etc/vulkan/icd.d/nvidia_icd.json',
            VK_DRIVER_FILES='/etc/vulkan/icd.d/nvidia_icd.json',
            CUDA_VISIBLE_DEVICES='0,1,2,3', OMNIGIBSON_HEADLESS='1',
            OMNIGIBSON_DATA_PATH=str(self.data), CAP_HARNESS_SAM3_URL=args.sam3_url)
        self.compat = self.control/'behavior_native_runtime.py'
        self.gpu_slots = {gpu: threading.Lock() for gpu in self.gpus}

    def switch_arm(self, name):
        super().switch_arm(name)
        target = self.ws/'docs/behavior-api-contract.md'
        if not target.exists(): target.write_text(HARDWARE_DOC,encoding='utf-8')

    def status(self, phase, detail, **extra):
        with self._status_lock:
            super().status(phase, detail, **extra)

    def memory_instruction(self):
        if self.arm_name == 'vanilla':
            return ('ASPIRE 本任务技能库启用，初始为空。允许读取并更新 /workspace/skill-library；'
                '逐轮积累本组经验，注明来源版本、开发实例和观测证据，未验证想法必须单列。'
                '禁止预置技能、跨任务或跨方法经验。测试时冻结技能库与程序，不再更新。')
        return ('本组禁用技能库，/workspace/skill-library 是只读空目录；不得创建或使用其他技能库。'
            '可以读取本组历史代码、开发证据和 CHANGELOG，以继续迭代；不得访问其他任务或另一方法。')

    def sandbox(self, home, command):
        mounts = ['--bind',str(self.ws),'/workspace',
            '--ro-bind',str(self.ws/'docs'),'/workspace/docs',
            '--ro-bind',str(self.devroot),'/evidence']
        if self.arm_name != 'vanilla':
            mounts += ['--ro-bind',str(self.ws/'skill-library'),'/workspace/skill-library']
        return self.minimal_root(home)+mounts+['--chdir','/workspace','--']+command

    def preflight_isolation(self):
        enabled = self.arm_name == 'vanilla'
        check = '''from pathlib import Path
for p in ['/data','/home/amax/ws','/workspace/.claude','/workspace/.agents','/evidence/heldout25']:
 assert not Path(p).exists(),p
library=Path('/workspace/skill-library')
assert library.is_dir() and not list(library.iterdir())
enabled=ENABLED
try:
 (library/'.write_probe').write_text('probe')
except OSError:
 assert not enabled,'ASPIRE library must be writable'
else:
 (library/'.write_probe').unlink()
 assert enabled,'Disabled library must be read-only'
try:Path('/evidence/.write_probe').write_text('bad')
except OSError:pass
else:raise AssertionError('Evidence must be read-only')
print('ISOLATION_PASS')
'''.replace('ENABLED',repr(enabled))
        home = self.agent_home(self.arm_name+'_preflight')
        result = subprocess.run(self.sandbox(home,['/usr/bin/python3','-c',check]),
            env=self.env,text=True,capture_output=True,timeout=30)
        if result.returncode:
            raise RuntimeError('Isolation failed: '+result.stdout+result.stderr)
        save(self.arm/'isolation_verification.json',dict(passed=True,
            empty_initial_skill_library=True,skill_library_enabled=enabled,
            writable_task_local_library=enabled,external_paths_hidden=True,
            own_development_readonly=True,heldout_hidden=True,agent_home_fresh=True))
        self.status('isolation_passed','Method-specific skill policy and evidence isolation verified',
            skill_library_enabled=enabled)

    def generate(self, label, instructions, target, timeout=1800):
        job = self.control/'agents'/self.arm_name/label
        job.mkdir(parents=True,exist_ok=True)
        rules = '\n'.join(line for line in RULES.splitlines()
            if '/workspace/skill-library 初始为空' not in line)
        rules += '\n'+self.memory_instruction()
        rules += ('\n任务是完整的 turn on radio；抓住或抬起收音机不算完成。'
            '禁止读取原生状态、修改对象状态或调用 simulator，必须通过公开机器人动作物理交互。')
        prompt = instructions+'\n'+rules+'\n写完文件并完成静态自查后立即结束。'
        started = time.monotonic()
        for attempt in range(2):
            (job/f'prompt_{attempt}.txt').write_text(prompt,encoding='utf-8')
            self.status('codegen_'+label,'Generating one candidate using own development evidence',attempt=attempt)
            home = self.agent_home(self.arm_name+'_'+label+'_'+str(attempt))
            try:
                self.execute_agent(self.sandbox(home,[self.dsh,'--profile','headless',prompt]),
                    job/f'agent_{attempt}.log',timeout if attempt==0 else 600)
            except RuntimeError:
                if not target.is_file(): raise
            if self.arm_name != 'vanilla' and any((self.ws/'skill-library').iterdir()):
                raise RuntimeError('Disabled skill library was modified')
            ok,issues = self.validate_program(target)
            if ok: return round(time.monotonic()-started,1)
            prompt = instructions+'\n'+rules+f'\n静态审计失败：{issues}。修复完整程序到 /workspace/code/{target.name}。'
        raise RuntimeError(f'Candidate {label} failed static audit: {issues}')

    def initialize(self):
        source = Path(__file__).with_name('behavior_native_runtime.py')
        runtime_files = ['behavior_native_runtime.py', 'behavior_native_goal.py', 'behavior_runtime_compat.py']
        for filename in runtime_files:
            src = Path(__file__).with_name(filename)
            dst = self.control/filename
            if dst.exists() and sha(src) != sha(dst):
                raise RuntimeError('Frozen runtime differs: '+filename)
            if not dst.exists(): shutil.copyfile(src,dst)
        protocol = self.root/'protocol.json'
        hashes = {str(p):sha(p) for p in [Path(__file__), source,
            Path(__file__).parent/'core/behavior_contracts.py',
            Path(__file__).with_name('run_libero_long_task5_campaign.py'),
            Path(__file__).with_name('behavior_native_goal.py'),
            Path(__file__).with_name('behavior_runtime_compat.py'),
            Path(__file__).with_name('behavior_stage0_snapshot.py')]}
        self.framework_hashes = {str(p):sha(p) for p in [self.aspire/'src/cap_harness/behavior/planning.py',
            self.aspire/'src/cap_harness/behavior/adapter.py',self.aspire/'src/cap_harness/api.py',
            self.aspire/'src/cap_harness/runtime.py',self.aspire/'src/cap_harness/run.py',
            self.aspire/'src/cap_harness/behavior/registry.py',
            self.aspire/'src/cap_harness/behavior/config.py',
            Path('/home/amax/wzq/BEHAVIOR-1K/bddl3/bddl/activity_definitions/turning_on_radio/problem0.bddl'),
            Path('/home/amax/wzq/BEHAVIOR-1K/OmniGibson/omnigibson/tasks/task_base.py'),
            Path('/home/amax/wzq/BEHAVIOR-1K/OmniGibson/omnigibson/tasks/behavior_task.py'),
            Path('/home/amax/wzq/BEHAVIOR-1K/OmniGibson/omnigibson/termination_conditions/predicate_goal.py')]}
        if protocol.exists():
            stored = json.loads(protocol.read_text())
            if stored['implementation_hashes'] != hashes or stored['framework_hashes'] != self.framework_hashes:
                raise RuntimeError('Campaign implementation changed; refuse an unrecorded protocol change')
        else:
            save(protocol,dict(task='behavior/turning_on_radio/0',language=LANGUAGE,
                created_at=datetime.now(timezone.utc).isoformat(),development_seeds=DEV,test_seeds=TEST,
                excluded_diagnostic_seeds=[299],repair_rounds=ROUNDS,early_stop=False,
                stage0_enabled=True,fresh_shared_initial_policy=True,
                order=['ours','vanilla'],evaluation_protocol='whole-program fix loop; frozen program and library for test',
                per_test_agentic_policy_search=False,candidates_per_round=1,evolutionary_search=False,
                preloaded_skills=False,task_local_experience=True,cross_task_transfer=False,cross_method_transfer=False,
                skill_library_enabled={'stage0':False,'ours':False,'vanilla':True},
                aspire_skill_library_initially_empty=True,
                success_rule='BEHAVIOR native BDDL PredicateGoal: toggled_on radio',
                pickup_proxy_enabled=False,
                instance_partition='disjoint heldout from installed train task instances, not official hidden challenge test',
                sam3_url=self.args.sam3_url,worker_assignment='one live episode per GPU, next seed on completion',
                runtime=str(self.runtime),data_root=str(self.data),gpus=self.gpus,
                max_steps=self.args.max_steps,episode_timeout_s=self.args.episode_timeout,
                camera_names=list(CAMERAS),camera_width=512,camera_height=512,
                video_required_every_seed=True,expected_canonical_episodes=188,expected_camera_videos=564,
                infrastructure_retries_not_part_of_repair_budget=True,
                runtime_compatibility='unbatch initial joint state before native OmniGibson batching; add before/after frames for body motion',
                ours_diagnostics='existing dual-contract/causal/risk-selection engine with R1 arm-specific public telemetry and measured empty-jaw calibration',
                vanilla_selection='official dev successes, program_ok, newest version tie-break',
                ours_selection='existing robust score, official dev successes, program_ok, newest version tie-break',
                implementation_hashes=hashes,framework_hashes=self.framework_hashes))
            self.preflight_isolation()
        self.status('preflight_ready','Native BEHAVIOR goal and asymmetric skill-library protocol fixed')

    def video_info(self, run):
        info = {}
        for camera in CAMERAS:
            path = run/'media/videos'/(camera+'.mp4')
            if not path.is_file() or path.stat().st_size < 512: return None
            probe = subprocess.run(['ffprobe','-v','error','-select_streams','v:0','-show_entries',
                'stream=width,height,nb_frames:format=duration','-of','json',str(path)],capture_output=True,text=True,timeout=30)
            if probe.returncode: return None
            data = json.loads(probe.stdout)
            if not data.get('streams') or float(data.get('format',{}).get('duration',0)) <= 0: return None
            info[camera] = dict(path=str(path),bytes=path.stat().st_size,**data)
        return info

    def existing(self, folder, seed, program_sha):
        found = super().existing(folder,seed,program_sha)
        if found is None: return None
        run,_ = found
        evidence_path = run/'evaluation/protocol.json'
        if not evidence_path.is_file(): return None
        evidence = json.loads(evidence_path.read_text())
        rule = evidence.get('rule') or {}
        if rule.get('source') != 'OmniGibson BaseTask.success / native BDDL PredicateGoal':
            raise RuntimeError('Episode did not use the native BDDL goal: '+str(run))
        outcome = json.loads((run/'outcome.json').read_text())
        if bool(outcome.get('task_success')) != bool(evidence.get('protocol_success')):
            raise RuntimeError('Native success evidence disagrees with outcome: '+str(run))
        return found

    def run_seed(self, program, seed, folder, gpu, phase):
        with self.gpu_slots[gpu]:
            digest = sha(program)
            previous = self.existing(folder,seed,digest)
            if previous is not None: return previous
            for attempt in range(2):
                env = self.env.copy()
                env.update(OMNIGIBSON_GPU_ID=str(gpu),
                    OMNIGIBSON_APPDATA_PATH=str(self.root/'runtime_cache'/f'gpu{gpu}'),
                    CUDA_MPS_PIPE_DIRECTORY=str(self.root/'runtime_cache'/f'mps{gpu}'))
                folder.mkdir(parents=True,exist_ok=True)
                logs = folder/'logs';logs.mkdir(exist_ok=True)
                log = logs/f'seed_{seed:04d}_attempt{attempt}.log'
                command = [str(self.runtime/'bin/python'),'-u',str(self.compat),'run',
                    '--benchmark','behavior','--suite','turning_on_radio','--task-id','0','--seed',str(seed),
                    '--program',str(program),'--output-root',str(folder),'--flat-run-dir',
                    '--max-steps',str(self.args.max_steps),'--camera-width','512','--camera-height','512']
                self.status(phase,'Running fresh BEHAVIOR episode with three-camera video',seed=seed,gpu=gpu,attempt=attempt)
                with log.open('w',encoding='utf-8') as stream:
                    process = subprocess.Popen(command,cwd=self.aspire,env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
                    save(log.with_suffix('.started.json'),dict(pid=process.pid,seed=seed,gpu=gpu,
                        attempt=attempt,started_at=datetime.now(timezone.utc).isoformat()))
                    try: process.wait(timeout=self.args.episode_timeout)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGTERM)
                        try: process.wait(timeout=20)
                        except subprocess.TimeoutExpired: os.killpg(process.pid,signal.SIGKILL);process.wait()
                # A teardown exit 139 is accepted ONLY after complete artifacts and video validation.
                found = self.existing(folder,seed,digest)
                if found is not None:
                    run,videos = found
                    outcome = json.loads((run/'outcome.json').read_text())
                    if outcome.get('termination_reason') == 'harness_error':
                        raise RuntimeError(f'Infrastructure error on seed {seed}: {outcome.get("error")}')
                    save(log.with_suffix('.process.json'),dict(seed=seed,gpu=gpu,exit_code=process.returncode,
                        run_dir=str(run),outcome_present=True,three_videos_valid=True))
                    return run,videos
            raise RuntimeError(f'Seed {seed} has no complete outcome/three valid videos after infrastructure retry; see {log}')

    def sweep(self, program, seeds, folder, phase):
        if any(sha(Path(path)) != digest for path,digest in self.framework_hashes.items()):
            raise RuntimeError('ASPIRE framework changed during the campaign')
        folder.mkdir(parents=True,exist_ok=True)
        digest = sha(program)
        rows = {}
        pending = iter(seeds)
        with ThreadPoolExecutor(max_workers=min(len(self.gpus),len(seeds))) as pool:
            futures = {}
            for gpu in self.gpus:
                seed = next(pending, None)
                if seed is None: break
                futures[pool.submit(self.run_seed,program,seed,folder,gpu,phase)] = (seed,gpu)
            while futures:
                done, _ = wait(futures,return_when=FIRST_COMPLETED)
                for future in done:
                    seed,gpu = futures.pop(future)
                    run,videos = future.result()
                    outcome = json.loads((run/'outcome.json').read_text())
                    rows[str(seed)] = dict(seed=seed,run_dir=str(run),videos=videos,
                        **{key:outcome[key] for key in ['task_success','program_ok','steps_executed','termination_reason']})
                    save(folder/'progress.json',dict(completed=len(rows),total=len(seeds),passes=sum(bool(x['task_success']) for x in rows.values())))
                    self.status(phase,'Episode complete; three camera videos verified',completed=len(rows),total_seeds=len(seeds),
                        seed=seed,passes=sum(bool(x['task_success']) for x in rows.values()))
                    next_seed = next(pending,None)
                    if next_seed is not None:
                        futures[pool.submit(self.run_seed,program,next_seed,folder,gpu,phase)] = (next_seed,gpu)
        result = dict(program=str(program),program_sha256=digest,total_seeds=len(seeds),
            passes=sum(bool(x['task_success']) for x in rows.values()),
            program_ok_count=sum(bool(x['program_ok']) for x in rows.values()),
            video_complete_seeds=len(rows),expected_camera_videos=3*len(rows),results=rows,
            seed_dirs={seed:row['run_dir'] for seed,row in rows.items()})
        result['pass_rate'] = result['passes']/len(seeds)
        save(folder/'sweep_summary.json',result)
        self.status(phase+'_complete','Sweep complete; all three-camera videos validated',passes=result['passes'],total_seeds=len(seeds))
        return result

    def run_stage0(self):
        self.switch_arm('stage0')
        calibration_program = self.ws/'code/stage0_snapshot_calibration.py'
        if not calibration_program.exists():
            shutil.copyfile(Path(__file__).with_name('behavior_stage0_snapshot.py'),calibration_program)
        snapshot = self.sweep(calibration_program,[DEV[0]],self.devroot/'snapshot','stage0_snapshot_calibration')
        run = Path(snapshot['results'][str(DEV[0])]['run_dir'])
        raw = json.loads((run/'source/program-result.json').read_text()).get('result') or {}
        if not raw.get('calibration'): raise RuntimeError('Stage 0 did not produce empty-gripper calibration')
        arms = {}
        for arm, readings in raw['calibration'].items():
            readings = [float(x) for x in readings]
            spread = max(readings)-min(readings)
            arms[arm] = dict(empty_readings=readings,empty_threshold=max(readings)+max(3*spread,0.001))
        self.calibration = dict(source_run=str(run),source_seed=DEV[0],units='normalized aperture',
            rule='max measured empty-close reading + max(3 * measured range, 0.001 numerical margin)',arms=arms)
        save(self.root/'hardware_calibration.json',self.calibration)
        save(self.ws/'docs/hardware_calibration.json',self.calibration)
        probe = self.ws/'code/probe_prompts.py'
        if not probe.exists():
            self.generate('stage0_probe',
                f'任务：{LANGUAGE}。读取 /evidence/snapshot 的初始图像、权威任务语言和硬件标定。'
                '不要读任何旧场景、技能或任务解法。根据画面编写公开感知探针，测试目标和可能承载物的 SAM3 文本描述，'
                '记录各候选得分、掩码和 odom 点云范围。只观察，不导航、不抓取；末尾调用 open_gripper(arm="primary") 产生视频。'
                '保存 /workspace/code/probe_prompts.py。',probe,1200)
        self.sweep(probe,[DEV[0]],self.devroot/'probe','stage0_probe')
        initial = self.ws/'code/v00_initial.py'
        if not initial.exists():
            self.generate('stage0_initial',
                f'任务：{LANGUAGE}。阅读 /evidence/snapshot、/evidence/probe 的图像和公开感知结果，以及 /workspace/docs 文档。'
                '从当前场景生成完整的泛化初始程序，输出 /workspace/task_analysis.md 和 /workspace/code/v00_initial.py。'
                '按实际可见证据决定搜索、导航、接近、定位可操作开关、物理交互及开启验证；抓取或抬升不等于开机，不要假设目标已可见或可达。'
                '用运行时点云和机器人状态推导姿态，检查每个公开 API 的真实返回字段和控制错误。'
                'BEHAVIOR 默认是内置 cuRobo；不可调用未注册的 PyRoKi。Stage 0 发现只写场景分析，不预填技能库。',initial,2400)
        return self.sweep(initial,DEV,self.devroot/'dev_v00','stage0_dev_v00')

    def diagnose(self, version, sweep, attributor, previous=None):
        target = self.arm/f'contract_brief_{version}.json'
        if target.exists(): return json.loads(target.read_text())
        self.status('diagnose_'+version,'Evaluating R1 Pro dual contracts over eight development instances')
        result = attributor.summarize(version_name=version,
            seed_run_dirs={int(seed):Path(row['run_dir']) for seed,row in sweep['results'].items()},
            prev_passing_seeds=previous)
        save(target,result)
        return result

    def run_arm(self, name, baseline):
        self.switch_arm(name)
        source = self.stage0/'workspace'
        initial = self.ws/'code/v00_initial.py'
        if not initial.exists():
            self.preflight_isolation()
            shutil.copyfile(source/'code/v00_initial.py',initial)
            shutil.copyfile(source/'task_analysis.md',self.ws/'task_analysis.md')
            shutil.copyfile(self.root/'hardware_calibration.json',self.ws/'docs/hardware_calibration.json')
            shutil.copytree(self.stage0/'evaluations/dev_v00',self.devroot/'dev_v00',copy_function=os.link)
        if sha(initial) != baseline['program_sha256']: raise RuntimeError('Shared initial program hash differs')
        hp = self.arm/'training_history.json'
        history = json.loads(hp.read_text()) if hp.exists() else dict(arm=name,development_seeds=DEV,repair_rounds=ROUNDS,versions=[])
        attributor = BehaviorAttributor(BehaviorDiagnostics(self),self.calibration) if name=='ours' else None
        if attributor:
            calibrated_contracts.LONG_HORIZON_VOCAB_DOC = (
                calibrated_contracts.LONG_HORIZON_VOCAB_DOC
                .replace('R1 Pro manipulation task', 'R1 Pro full turning-on-radio task')
                .replace('R1 Pro pickup task', 'R1 Pro full turning-on-radio task')
            ) + (
                '\nTask completion is turning the radio ON. Picking up, lifting, holding, or approaching '
                'the radio does not establish task completion. Diagnose switch localization, contact '
                'and visible state change from public images and telemetry. Never infer a switch '
                'activation from gripper aperture alone or require a grasp if the policy presses in place.')

        def make_entry(version, program, sweep, seconds):
            item = dict(version=version,program=str(program),program_sha256=sha(program),passes=sweep['passes'],
                pass_rate=sweep['pass_rate'],program_ok_count=sweep['program_ok_count'],codegen_wall_s=seconds,
                sweep_dir=str(self.devroot/('dev_'+version)),video_complete_seeds=len(DEV))
            if attributor:
                prior = history['versions'][-1] if history['versions'] else None
                prior_seeds = prior.get('passed_seeds',[]) if prior else []
                brief = self.diagnose(version,sweep,attributor,prior_seeds)
                item.update(robust_selection_score=brief['robust_selection_score'],mean_sat_stage_ratio=brief['mean_sat_stage_ratio'],
                    mean_max_deviation=brief['mean_max_deviation'],fragile_passes_count=len(brief['fragile_passes']),
                    passed_seeds=brief['passed_seeds'])
            return item

        if not history['versions']:
            history['versions'].append(make_entry('v00',initial,baseline,0))
            self.skill_snapshot(self.arm/'skill_snapshots/v00')
            save(hp,history)

        def ranking(item):
            base = (item['passes'],item['program_ok_count'],int(item['version'][1:]))
            return (item['robust_selection_score'],)+base if name=='ours' else base

        for index in range(1,ROUNDS+1):
            version = f'v{index:02d}'
            if any(v['version']==version for v in history['versions']): continue
            best = max(history['versions'],key=ranking)
            lines = '\n'.join(f"{v['version']}: {v['passes']}/{len(DEV)} task_success, {v['program_ok_count']}/{len(DEV)} program_ok; code=/workspace/code/{Path(v['program']).name}; evidence=/evidence/dev_{v['version']}" for v in history['versions'])
            extra = ''
            if attributor:
                briefs = [json.loads((self.arm/f'contract_brief_{tag}.json').read_text())
                    for tag in dict.fromkeys([best['version'],history['versions'][-1]['version']])]
                save(self.ws/'diagnostic.json',briefs)
                extra = '读取 /workspace/diagnostic.json 中最佳版和上一轮的双契约及因果诊断；优先处理共性错误，同时核验关键图像，诊断读数不等于物理事实。保留已有效子目标。'
            candidate = self.ws/'code'/(version+'_repair.py')
            seconds = self.generate(version,
                f'你是 BEHAVIOR 收音机任务 {name} 组开发者。第 {index}/{ROUNDS} 轮修复。任务：{LANGUAGE}。\n'
                '仅可读本组 /workspace 与 /evidence。/workspace/docs 是公开 API 与本轮硬件标定；'
                'task_analysis.md、CHANGELOG.md 和代码历史是本任务已有经验；技能库是否可用以本组规则为准。\n'
                f'开发历史（实例 26..33）：\n{lines}\n基线 /workspace/code/{Path(best["program"]).name}。\n'
                '允许学习本组全部历史的开发结果，不只看当前最佳。检查目标身份、可操作部位、接触与开机证据；不能把抓起收音机或动作无错返回当作开机成功。\n'
                +extra+f'\n保存唯一完整候选 /workspace/code/{candidate.name}；追加 CHANGELOG。'+self.memory_instruction(),candidate,2400)
            sweep = self.sweep(candidate,DEV,self.devroot/('dev_'+version),name+'_dev_'+version)
            history['versions'].append(make_entry(version,candidate,sweep,seconds))
            self.skill_snapshot(self.arm/'skill_snapshots'/version)
            save(hp,history)
        best = max(history['versions'],key=ranking)
        frozen = self.arm/'frozen';frozen.mkdir(exist_ok=True)
        selected = frozen/'fix_code.py'
        if not selected.exists(): shutil.copyfile(best['program'],selected)
        if sha(selected)!=best['program_sha256']: raise RuntimeError('Frozen selected source differs')
        self.skill_snapshot(frozen/'skill-library')
        manifest = {str(p.relative_to(frozen)):sha(p) for p in frozen.rglob('*') if p.is_file()}
        save(self.arm/'freeze_manifest.json',dict(selected_version=best['version'],files=manifest,
            freeze_time=datetime.now(timezone.utc).isoformat(),heldout_updates_allowed=False))
        history.update(selected_version=best['version'],selected_sha256=best['program_sha256']);save(hp,history)
        test = self.sweep(selected,TEST,self.arm/'heldout25',name+'_heldout25')
        if manifest!={str(p.relative_to(frozen)):sha(p) for p in frozen.rglob('*') if p.is_file()}:
            raise RuntimeError('Frozen artifacts changed during testing')
        summary = dict(arm=name,selected_version=best['version'],dev_passes=best['passes'],dev_total=len(DEV),
            test_passes=test['passes'],test_total=len(TEST),test_program_ok=test['program_ok_count'],
            repair_dev_camera_videos=ROUNDS*len(DEV)*3,shared_initial_camera_videos=len(DEV)*3,
            test_camera_videos=len(TEST)*3,heldout_frozen_hashes_verified=True)
        save(self.arm/'arm_summary.json',summary)
        self.status(name+'_complete','Eight repair rounds and frozen test evaluation complete; all three-camera videos verified',summary=summary)
        return summary

    def run(self):
        self.initialize()
        preflight = self.control/'four_gpu_preflight.json'
        if not preflight.exists():
            for method in ['stage0','ours','vanilla']:
                self.switch_arm(method)
                self.preflight_isolation()
            self.switch_arm('stage0')
            probe = self.control/'runtime_smoke.py'
            probe.write_text('context = get_task_context()\n'
                'state = get_robot_state()\n'
                'opened = open_gripper(arm="primary")\n'
                'if not opened.ok: raise Exception("Preflight control failed")\n'
                'result = {"language": context.language, "embodiment": state.embodiment, "ok": opened.ok}\n',
                encoding='utf-8')
            self.status('four_gpu_preflight','Checking real native resets and three-camera recording on all GPUs; seed 299 excluded from learning')
            results = {}
            with ThreadPoolExecutor(max_workers=len(self.gpus)) as pool:
                futures = {pool.submit(self.run_seed,probe,299,self.control/'gpu_preflight'/f'gpu{gpu}',
                    gpu,'four_gpu_preflight'):gpu for gpu in self.gpus}
                for future in futures:
                    run,videos = future.result()
                    outcome = json.loads((run/'outcome.json').read_text())
                    if not outcome['program_ok'] or outcome['task_success']:
                        raise RuntimeError('Native preflight must execute cleanly without solving the task')
                    result = json.loads((run/'source/program-result.json').read_text()).get('result') or {}
                    if result.get('language') != LANGUAGE:
                        raise RuntimeError('Runtime still exposes the pickup task instead of the full task')
                    results[str(futures[future])] = dict(run_dir=str(run),videos=videos,passed=True)
            save(preflight,dict(passed=True,results=results,excluded_seed=299,
                resource_samples=str(self.control/'resources.jsonl')))
        baseline = self.run_stage0()
        ours = self.run_arm('ours',baseline)
        vanilla = self.run_arm('vanilla',baseline)
        result = dict(task='behavior/turning_on_radio/0',ours=ours,vanilla=vanilla,
            initial_dev_passes=baseline['passes'],expected_camera_videos=564,complete=True)
        save(self.root/'campaign_summary.json',result)
        self.status('complete','Both methods finished; development and test videos complete',summary=result)


def resource_sampler(control, stopped):
    commands = {
        'gpus':['nvidia-smi','--query-gpu=index,memory.used,memory.free,utilization.gpu','--format=csv,noheader,nounits'],
        'processes':['nvidia-smi','--query-compute-apps=gpu_uuid,pid,used_gpu_memory','--format=csv,noheader,nounits'],
    }
    while not stopped.is_set():
        row = dict(at=datetime.now(timezone.utc).isoformat(),loadavg=os.getloadavg())
        for key,command in commands.items():
            try:
                result = subprocess.run(command,capture_output=True,text=True,timeout=8)
                row[key] = result.stdout.strip().splitlines()
            except Exception as error: row[key] = str(error)
        with (control/'resources.jsonl').open('a',encoding='utf-8') as stream:
            stream.write(json.dumps(row)+'\n')
        stopped.wait(10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--campaign-root',required=True)
    parser.add_argument('--aspire-root',default='/home/amax/ws/EAO/ASPIRE')
    parser.add_argument('--runtime',default='/home/amax/.conda/envs/behavior')
    parser.add_argument('--data-root',default='/home/amax/wzq/BEHAVIOR-1K/datasets')
    parser.add_argument('--gpus',default='0,1,2,3')
    parser.add_argument('--sam3-url',default='http://127.0.0.1:18414')
    parser.add_argument('--max-steps',type=int,default=6000)
    parser.add_argument('--episode-timeout',type=int,default=7200)
    args = parser.parse_args()
    args.gpu = int(args.gpus.split(',')[0])
    campaign = Campaign(args)
    with (campaign.control/'campaign.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        save(campaign.control/'process.json',dict(pid=os.getpid(),started_at=datetime.now(timezone.utc).isoformat()))
        stopped = threading.Event()
        threading.Thread(target=resource_sampler,args=(campaign.control,stopped),daemon=True).start()
        try: campaign.run()
        except Exception as error:
            campaign.status('failed',str(error));raise
        finally: stopped.set()


if __name__ == '__main__': main()
