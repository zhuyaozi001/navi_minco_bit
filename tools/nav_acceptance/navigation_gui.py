#!/usr/bin/env python3
"""Interactive launcher for the 31-point navigation benchmark."""
import json
import math
import os
from pathlib import Path
import random
import re
import secrets
import signal
import subprocess
import time
import tkinter as tk
from tkinter import messagebox, ttk

from PIL import Image, ImageTk
from waypoint_benchmark import SEVEN_REGION_POINTS, digest, sample_seven_regions

HERE = Path(__file__).resolve().parent
ARTIFACTS = Path('/home/gwood/codex_artifacts/module_repair/random_route_candidates')
RUNNER = ARTIFACTS / 'run_blue_recovery_smooth_direct_start_domain228_20261211.py'
PRIOR = ARTIFACTS / 'lidar_down03_20261211/prior_bundle'
RVIZ = Path('/home/gwood/bit_ws_mnt/src/navigation/navi2_bringup/config/our.rviz')
DATA = Path('/home/gwood/codex_artifacts/blue_points_20261211/gui_runs')
ROUTE = 'route_gui'
DOMAIN = '228'


class NavigationGUI:
    def __init__(self, root):
        self.root = root
        self.root.title('导航 Benchmark · 31 个点')
        self.root.geometry('1370x900')
        self.root.minsize(1100, 730)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.catalog = json.loads(SEVEN_REGION_POINTS.read_text(encoding='utf-8'))
        self.points = {p['number']: p for p in self.catalog['points']}
        self.selected = []
        self.children = []
        self.child_logs = []
        self.runner = None
        self.gz = None
        self.run_id = self.new_run_id()
        self.result_path = None
        self.camera_phase = 0
        self.camera_call = None
        self.camera_after = 0
        self.closed = False
        self.seed = None
        self.build()
        self.open_visualizers()
        self.root.after(1000, self.tick)

    @staticmethod
    def new_run_id():
        return 'gui_' + time.strftime('%Y%m%d_%H%M%S') + '_' + secrets.token_hex(3)

    def build(self):
        outer = ttk.Frame(self.root, padding=10)
        outer.pack(fill='both', expand=True)
        ttk.Label(outer, text='31 点导航路线', font=('Sans', 18, 'bold')).pack(anchor='w')
        ttk.Label(outer, text='随机：每区抽 1 点，按区域 1→7 排列；手动：按顺序点击地图或输入编号。第一个点是出生点。').pack(anchor='w', pady=(3, 8))
        body = ttk.Frame(outer)
        body.pack(fill='both', expand=True)
        map_frame = ttk.Frame(body)
        map_frame.pack(side='left', fill='both', expand=True)
        image = Image.open(HERE / 'seven_region_map.png').convert('RGB')
        image.thumbnail((1030, 700), Image.Resampling.LANCZOS)
        self.w, self.h = image.size
        self.photo = ImageTk.PhotoImage(image)
        self.canvas = tk.Canvas(map_frame, width=self.w, height=self.h, bg='white', highlightthickness=0)
        self.canvas.pack(anchor='nw', fill='both', expand=True)
        self.canvas.create_image(0, 0, image=self.photo, anchor='nw')
        self.canvas.bind('<Button-1>', self.map_click)
        side = ttk.Frame(body, padding=(15, 0, 0, 0), width=260)
        side.pack(side='right', fill='y')
        ttk.Label(side, text='选择路线', font=('Sans', 13, 'bold')).pack(anchor='w', pady=(0, 8))
        self.mode = tk.StringVar(value='random')
        ttk.Radiobutton(side, text='随机：每区选一点', variable=self.mode, value='random').pack(anchor='w')
        ttk.Radiobutton(side, text='手动：依次选点', variable=self.mode, value='manual').pack(anchor='w', pady=(0, 8))
        ttk.Label(side, text='随机种子（留空自动生成）').pack(anchor='w')
        self.seed_entry = ttk.Entry(side, width=25)
        self.seed_entry.pack(fill='x', pady=(2, 4))
        ttk.Button(side, text='随机抽一条路线', command=self.random_route).pack(fill='x', pady=3)
        ttk.Separator(side).pack(fill='x', pady=9)
        ttk.Label(side, text='手动输入编号（空格或逗号分隔）').pack(anchor='w')
        self.manual_entry = ttk.Entry(side, width=25)
        self.manual_entry.pack(fill='x', pady=(2, 4))
        ttk.Button(side, text='按输入顺序选点', command=self.manual_from_text).pack(fill='x', pady=3)
        row = ttk.Frame(side); row.pack(fill='x', pady=3)
        ttk.Button(row, text='撤销上一个', command=self.undo).pack(side='left', expand=True, fill='x')
        ttk.Button(row, text='清空', command=self.clear).pack(side='left', expand=True, fill='x', padx=(4, 0))
        ttk.Separator(side).pack(fill='x', pady=9)
        ttk.Label(side, text='路线（最多 7 点）', font=('Sans', 11, 'bold')).pack(anchor='w')
        self.route_text = tk.StringVar(value='尚未选择')
        ttk.Label(side, textvariable=self.route_text, wraplength=245, justify='left').pack(anchor='w', fill='x', pady=6)
        self.start_button = ttk.Button(side, text='确定并开始运行', command=self.start)
        self.start_button.pack(fill='x', pady=(7, 3))
        self.stop_button = ttk.Button(side, text='停止本轮', command=self.stop, state='disabled')
        self.stop_button.pack(fill='x', pady=3)
        self.status = tk.StringVar(value='请选择路线；Gazebo 场景将在开始运行后加载。')
        ttk.Label(side, textvariable=self.status, wraplength=245, justify='left', foreground='#235b84').pack(anchor='w', fill='x', pady=(12, 4))
        ttk.Label(side, text='设定：0.40 m 体素，15 cm 到点；使用出生位姿及仿真 IMU 真值。画线是目标顺序，不是规划路径。', wraplength=245, foreground='#666666').pack(anchor='w', pady=4)

    def pixel(self, point):
        # Axis calibration from numbered.png, including its plot margins.
        return self.w * (0.0942 + point['x'] * 0.0289), self.h * (0.909 - point['y'] * 0.0523)

    def map_click(self, event):
        if self.running():
            return
        choice, dist = min(((n, math.hypot(event.x-self.pixel(p)[0], event.y-self.pixel(p)[1]))
                            for n, p in self.points.items()), key=lambda pair: pair[1])
        if dist > 20:
            return
        if len(self.selected) >= 7:
            messagebox.showinfo('路线已满', '最多选择 7 个点；可撤销或清空。')
            return
        self.mode.set('manual')
        self.seed = None
        self.selected.append(choice)
        self.redraw()

    def random_route(self):
        if self.running(): return
        try:
            text = self.seed_entry.get().strip()
            seed = int(text) if text else secrets.randbelow(2**31)
            self.seed_entry.delete(0, 'end'); self.seed_entry.insert(0, str(seed))
            self.selected = [p['point_number'] for p in sample_seven_regions(self.catalog, 1, seed)[0]['points']]
            self.seed = seed
            self.mode.set('random')
            self.redraw()
        except ValueError as error:
            messagebox.showerror('随机种子无效', str(error))

    def manual_from_text(self):
        if self.running(): return
        try:
            values = [int(x) for x in re.split(r'[\s,，、]+', self.manual_entry.get().strip()) if x]
            if not 2 <= len(values) <= 7 or any(v not in self.points for v in values):
                raise ValueError('请输入 2～7 个 1 到 31 的编号。')
            self.selected = values; self.seed = None; self.mode.set('manual'); self.redraw()
        except ValueError as error:
            messagebox.showerror('点位无效', str(error))

    def undo(self):
        if not self.running() and self.selected:
            self.selected.pop(); self.mode.set('manual'); self.seed = None; self.redraw()

    def clear(self):
        if not self.running():
            self.selected = []; self.seed = None; self.redraw()

    def redraw(self):
        self.canvas.delete('selection')
        positions = [self.pixel(self.points[n]) for n in self.selected]
        for a, b in zip(positions, positions[1:]):
            self.canvas.create_line(*a, *b, fill='#ed7d20', width=3, arrow='last', tags='selection')
        for i, (x, y) in enumerate(positions):
            self.canvas.create_oval(x-10, y-10, x+10, y+10, fill='#1668c2', outline='white', width=2, tags='selection')
            self.canvas.create_text(x, y, text=str(i+1), fill='white', font=('Sans', 9, 'bold'), tags='selection')
        self.route_text.set(' → '.join(map(str, self.selected)) if self.selected else '尚未选择')

    def env(self, gui=False):
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = DOMAIN
        env['IGN_PARTITION'] = f'fixed_{self.run_id}_{ROUTE}'
        env['GZ_PARTITION'] = env['IGN_PARTITION']
        if gui:
            env['LIBGL_ALWAYS_SOFTWARE'] = '1'
            resource = '/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation/resource/models'
            for key in ('IGN_GAZEBO_RESOURCE_PATH', 'GZ_SIM_RESOURCE_PATH', 'SDF_PATH', 'IGN_FILE_PATH'):
                env[key] = resource + ':' + env.get(key, '')
        return env

    def launch(self, label, cmd, env):
        log_dir = DATA / self.run_id
        log_dir.mkdir(parents=True, exist_ok=True)
        log = (log_dir / (label + '.log')).open('w')
        proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append(proc); self.child_logs.append(log)
        return proc

    def open_visualizers(self):
        try:
            self.rviz = self.launch('rviz', ['rviz2', '-d', str(RVIZ), '--ros-args', '-p', 'use_sim_time:=true'], self.env(True))
            self.open_gazebo()
        except OSError as error:
            self.status.set('可视化程序启动失败：' + str(error))

    def open_gazebo(self):
        self.gz = self.launch('gazebo_gui', ['ign', 'gazebo', '-g', '--gui-config', str(HERE / 'overhead_camera_gui.config')], self.env(True))

    def running(self):
        return self.runner is not None and self.runner.poll() is None

    def start(self):
        if self.running(): return
        if not 2 <= len(self.selected) <= 7:
            messagebox.showwarning('请先选择路线', '选择或输入 2～7 个点；第一个点作为出生点。')
            return
        if self.mode.get() == 'random' and len(self.selected) != 7:
            messagebox.showwarning('请先抽点', '随机模式需要先点击“随机抽一条路线”。')
            return
        # Avoid mixing two tests using the established ROS domain and simulator resources.
        existing = subprocess.run(['pgrep', '-f', '[r]un_blue_recovery_smooth_direct_start_domain228_20261211.py'], capture_output=True, text=True)
        if existing.returncode == 0:
            messagebox.showwarning('仿真正在运行', '检测到另一轮 benchmark 正在运行，请先等待它结束。')
            return
        if self.result_path is not None:
            if self.gz and self.gz.poll() is None:
                os.killpg(self.gz.pid, signal.SIGINT)
            self.run_id = self.new_run_id(); self.open_gazebo()
        out = DATA / self.run_id
        out.mkdir(parents=True, exist_ok=True)
        pts = []
        for number in self.selected:
            point = self.points[number]
            region = next(i for i, group in enumerate(self.catalog['regions'], 1) if number in group)
            pts.append({'point_number': number, 'region': f'region_{region}', 'x': point['x'], 'y': point['y']})
        manifest = out / 'routes.json'
        manifest.write_text(json.dumps({'points_per_route': len(pts), 'seed': self.seed,
            'sampling': self.mode.get(), 'source_files': [{'path': str(SEVEN_REGION_POINTS), 'sha256': digest(SEVEN_REGION_POINTS)}],
            'limitations': 'Original screenshot-derived coordinates; no new collision or static reachability validation.',
            'routes': [{'id': ROUTE, 'points': pts}]}, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        cmd = ['/usr/bin/python3', str(RUNNER), ROUTE, '--run-id', self.run_id, '--sim-seconds', '660',
               '--delay-manager', '--lean-record', '--prior', str(PRIOR), '--waypoints', str(manifest)]
        try:
            self.runner = self.launch('runner', cmd, self.env())
        except OSError as error:
            messagebox.showerror('启动失败', str(error)); return
        self.result_path = ARTIFACTS / 'runs' / self.run_id / ROUTE / 'waypoints/result.json'
        self.camera_phase = 1; self.camera_after = time.monotonic() + 8
        self.start_button.config(state='disabled'); self.stop_button.config(state='normal')
        self.status.set('仿真启动中，正在等待定位和导航。')

    def camera_step(self):
        if not self.running() or not self.camera_phase:
            return
        if self.gz is None or self.gz.poll() is not None:
            self.camera_phase = 0
            self.status.set('Gazebo 窗口已退出；仿真仍在运行。')
            return
        if self.camera_call is not None:
            if self.camera_call.poll() is None:
                return
            output = self.camera_call.communicate()[0]
            success = self.camera_call.returncode == 0 and b'data: true' in output
            self.camera_call = None
            if success:
                self.camera_phase += 1
                if self.camera_phase > 2:
                    self.camera_phase = 0
            self.camera_after = time.monotonic() + (3 if success else 2)
            return
        if time.monotonic() < self.camera_after:
            return
        # Wait for a synchronized sensor frame: the simulated vehicle is then spawned.
        backend_log = ARTIFACTS / 'runs' / self.run_id / ROUTE / 'backend.log'
        try:
            if 'first synchronized front-end frame' not in backend_log.read_text(errors='replace'):
                return
        except OSError:
            return
        req = 'data: "sentry"' if self.camera_phase == 1 else 'x: -0.01, y: 0, z: 6'
        service = '/gui/follow' if self.camera_phase == 1 else '/gui/follow/offset'
        kind = 'ignition.msgs.StringMsg' if self.camera_phase == 1 else 'ignition.msgs.Vector3d'
        self.camera_call = subprocess.Popen(['ign', 'service', '-s', service, '--reqtype', kind, '--reptype',
                                 'ignition.msgs.Boolean', '--timeout', '1500', '--req', req],
                                env=self.env(True), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                start_new_session=True)

    def tick(self):
        if self.closed: return
        self.camera_step()
        if self.result_path and self.result_path.exists():
            try:
                data = json.loads(self.result_path.read_text())
                stages = data.get('stages', [])
                if data['status'] == 'starting': message = '等待定位可信和导航启动。'
                elif data['status'] == 'running':
                    last = stages[-1] if stages else {}
                    state = {'running': '前往中', 'passed': '已到达', 'failed': '未到达'}.get(last.get('status'), last.get('status', ''))
                    message = f"运行中：目标 {last.get('target', {}).get('point_number', '?')} 号点，{state}"
                else:
                    state = {'passed': '完成', 'failed': '未完成', 'invalid': '无效运行'}.get(data['status'], data['status'])
                    message = f"本轮结果：{state}；已记录 {len(stages)} 段。"
                    if data.get('reason'): message += '\n' + data['reason']
                self.status.set(message)
            except (OSError, ValueError, KeyError):
                pass
        if self.runner is not None and self.runner.poll() is not None:
            self.start_button.config(state='normal'); self.stop_button.config(state='disabled')
            if self.result_path and not self.result_path.exists():
                self.status.set('仿真未启动成功，请查看 ' + str(DATA / self.run_id / 'runner.log'))
        self.root.after(1000, self.tick)

    def stop(self):
        if self.running():
            os.killpg(self.runner.pid, signal.SIGINT)
            self.status.set('正在停止本轮并清理仿真进程。')
            self.stop_button.config(state='disabled')

    def close(self):
        self.closed = True
        self.stop()
        for proc in self.children:
            if proc is not self.runner and proc.poll() is None:
                try: os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError: pass
        for log in self.child_logs:
            log.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    NavigationGUI(root)
    root.mainloop()


if __name__ == '__main__':
    main()
