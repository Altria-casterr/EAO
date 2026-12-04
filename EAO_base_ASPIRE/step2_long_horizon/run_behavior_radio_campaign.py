"""8-development/25-test BEHAVIOR radio campaign, six repairs per method.

Whole-program development and frozen-program testing, matching the preceding
controlled comparison. This is distinct from the upstream per-test agentic protocol.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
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

DEV = list(range(26, 34))
TEST = list(range(1, 26))
CAMERAS = ('head', 'left_wrist', 'right_wrist')
LANGUAGE = 'pick up the red radio'

HARDWARE_DOC = """# Public BEHAVIOR robot/API contract
Task: pick up the red radio. Do not read or infer a hidden evaluator threshold.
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
            OMNIGIBSON_DATA_PATH=str(self.data), CAP_HARNESS_SAM3_URL='http://127.0.0.1:18114')
        self.compat = self.control/'runtime_compat.py'
        self.gpu_slots = {gpu: threading.Lock() for gpu in self.gpus}

    def switch_arm(self, name):
        super().switch_arm(name)
        target = self.ws/'docs/behavior-api-contract.md'
        if not target.exists(): target.write_text(HARDWARE_DOC,encoding='utf-8')

    def status(self, phase, detail, **extra):
        with self._status_lock:
            super().status(phase, detail, **extra)

    def initialize(self):
        source = Path(__file__).with_name('behavior_runtime_compat.py')
        if not self.compat.exists(): shutil.copyfile(source,self.compat)
        protocol = self.root/'protocol.json'
        hashes = {str(p):sha(p) for p in [Path(__file__), source,
            Path(__file__).parent/'core/behavior_contracts.py',
            Path(__file__).with_name('run_libero_long_task5_campaign.py')]}
        self.framework_hashes = {str(p):sha(p) for p in [self.aspire/'src/cap_harness/behavior/planning.py',
            self.aspire/'src/cap_harness/behavior/adapter.py',self.aspire/'src/cap_harness/api.py',
            self.aspire/'src/cap_harness/runtime.py',self.aspire/'src/cap_harness/run.py']}
        if protocol.exists():
            stored = json.loads(protocol.read_text())
            if stored['implementation_hashes'] != hashes or stored['framework_hashes'] != self.framework_hashes:
                raise RuntimeError('Campaign implementation changed; refuse an unrecorded protocol change')
        else:
            save(protocol,dict(task='behavior/turning_on_radio/0',language=LANGUAGE,
                created_at=datetime.now(timezone.utc).isoformat(),development_seeds=DEV,test_seeds=TEST,
                excluded_diagnostic_seeds=[299],repair_rounds=6,early_stop=False,
                stage0_enabled=True,fresh_shared_initial_policy=True,
                order=['ours','vanilla'],evaluation_protocol='whole-program fix loop; frozen program and library for test',
                per_test_agentic_policy_search=False,candidates_per_round=1,evolutionary_search=False,
                preloaded_skills=False,task_local_experience=True,cross_task_transfer=False,cross_method_transfer=False,
                runtime=str(self.runtime),data_root=str(self.data),gpus=self.gpus,
                max_steps=self.args.max_steps,episode_timeout_s=self.args.episode_timeout,
                camera_names=list(CAMERAS),camera_width=512,camera_height=512,
                video_required_every_seed=True,expected_canonical_episodes=156,expected_camera_videos=468,
                infrastructure_retries_not_part_of_repair_budget=True,
                runtime_compatibility='unbatch initial joint state before native OmniGibson batching; add before/after frames for body motion',
                ours_diagnostics='existing dual-contract/causal/risk-selection engine with R1 arm-specific public telemetry and measured empty-jaw calibration',
                vanilla_selection='official dev successes, program_ok, newest version tie-break',
                ours_selection='existing robust score, official dev successes, program_ok, newest version tie-break',
                implementation_hashes=hashes,framework_hashes=self.framework_hashes))
            self.preflight_isolation()
        self.status('preflight_ready','BEHAVIOR protocol fixed; task/method isolation and empty task-local memory enabled')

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
        with ThreadPoolExecutor(max_workers=min(len(self.gpus),len(seeds))) as pool:
            futures = {pool.submit(self.run_seed,program,seed,folder,self.gpus[i%len(self.gpus)],phase):seed
                for i,seed in enumerate(seeds)}
            for future in as_completed(futures):
                seed = futures[future]
                run,videos = future.result()
                outcome = json.loads((run/'outcome.json').read_text())
                rows[str(seed)] = dict(seed=seed,run_dir=str(run),videos=videos,
                    **{key:outcome[key] for key in ['task_success','program_ok','steps_executed','termination_reason']})
                save(folder/'progress.json',dict(completed=len(rows),total=len(seeds),passes=sum(bool(x['task_success']) for x in rows.values())))
                self.status(phase,'Episode complete; three camera videos verified',completed=len(rows),total_seeds=len(seeds),
                    seed=seed,passes=sum(bool(x['task_success']) for x in rows.values()))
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
                '按实际可见证据决定是否需要搜索、导航、接近、抓取、抬升和验证；不要假设初始化时目标已可见或可达。'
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
        history = json.loads(hp.read_text()) if hp.exists() else dict(arm=name,development_seeds=DEV,repair_rounds=6,versions=[])
        attributor = BehaviorAttributor(BehaviorDiagnostics(self),self.calibration) if name=='ours' else None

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

        for index in range(1,7):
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
                f'你是 BEHAVIOR 收音机任务 {name} 组开发者。第 {index}/6 轮修复。任务：{LANGUAGE}。\n'
                '仅可读本组 /workspace 与 /evidence。/workspace/docs 是公开 API 与本轮硬件标定；'
                'task_analysis.md、CHANGELOG.md 和 skill-library 是本任务已有经验。\n'
                f'开发历史（实例 26..33）：\n{lines}\n基线 /workspace/code/{Path(best["program"]).name}。\n'
                '允许学习本组全部历史的开发结果，不只看当前最佳。检查真实运动、目标身份与持物证据；不能把无错返回当作抓取成功。\n'
                +extra+f'\n保存唯一完整候选 /workspace/code/{candidate.name}；追加 CHANGELOG；更新本任务技能库，标注来源版本、开发实例和观测证据，未验证想法必须单列。',candidate,2400)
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
            repair_dev_camera_videos=6*len(DEV)*3,shared_initial_camera_videos=len(DEV)*3,
            test_camera_videos=len(TEST)*3,heldout_frozen_hashes_verified=True)
        save(self.arm/'arm_summary.json',summary)
        self.status(name+'_complete','Six repair rounds and frozen test evaluation complete; all three-camera videos verified',summary=summary)
        return summary

    def run(self):
        self.initialize()
        baseline = self.run_stage0()
        ours = self.run_arm('ours',baseline)
        vanilla = self.run_arm('vanilla',baseline)
        result = dict(task='behavior/turning_on_radio/0',ours=ours,vanilla=vanilla,
            initial_dev_passes=baseline['passes'],expected_camera_videos=468,complete=True)
        save(self.root/'campaign_summary.json',result)
        self.status('complete','Both methods finished; development and test videos complete',summary=result)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--campaign-root',required=True)
    parser.add_argument('--aspire-root',default='/home/amax/ws/EAO/ASPIRE')
    parser.add_argument('--runtime',default='/home/amax/.conda/envs/behavior')
    parser.add_argument('--data-root',default='/home/amax/wzq/BEHAVIOR-1K/datasets')
    parser.add_argument('--gpus',default='1,2')
    parser.add_argument('--max-steps',type=int,default=6000)
    parser.add_argument('--episode-timeout',type=int,default=2400)
    args = parser.parse_args()
    args.gpu = int(args.gpus.split(',')[0])
    campaign = Campaign(args)
    with (campaign.control/'campaign.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        save(campaign.control/'process.json',dict(pid=os.getpid(),started_at=datetime.now(timezone.utc).isoformat()))
        try: campaign.run()
        except Exception as error:
            campaign.status('failed',str(error));raise


if __name__ == '__main__': main()
