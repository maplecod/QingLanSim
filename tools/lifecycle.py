#!/usr/bin/env python3
"""查看和控制本机青岚仿真会话。命令行无需图形环境、ROS 或 PX4。"""
import argparse
import json
from pathlib import Path
import queue
import sys
import threading

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.dont_write_bytecode = True


BACKENDS = {'harmonic': 'Gazebo Harmonic', 'classic': 'Gazebo Classic', 'isaac': 'Isaac Sim'}
ACTIONS = {'on': '上电', 'off': '断电', 'pause': '暂停', 'resume': '继续',
           'reset': '一键复位', 'zero-odom': '里程计归零', 'save': '保存现场', 'restore': '恢复现场'}
STATES = {'off': '已断电', 'running': '运行中', 'paused': '已暂停', 'stopped': '已结束',
          'busy': '操作中', 'missing': '等待会话'}


def describe(row):
    """保留英文操作名，方便在无图形环境下复制到下一条命令。"""
    state = row['state']
    actions = ' '.join(row['actions']) or '无'
    saved = '有' if row['has_snapshot'] else '无'
    return (f"{row['backend']} / {row['kind']} · {row['scene']} · {STATES.get(state, state)}"
            f" · 历史现场 {saved} · 可用操作 {actions}\n{row['message']}").rstrip()


class PanelModel:
    """所有 Tk 更新均在主线程进行。后台任务只访问本地会话接口和结果队列。"""
    def __init__(self, service, state_dir, selected=None):
        self.service, self.state_dir = service, state_dir
        self.selected = selected
        self.sessions = {}
        self.pending = self.error = self.scan_error = ''
        self.scanning = False
        self.version = 0
        self.results = queue.Queue()

    @property
    def current(self):
        return self.sessions.get(self.selected, {})

    def enabled(self, action):
        row = self.current
        return (not self.pending and row.get('state') in ('off', 'running', 'paused')
                and (action != 'restore' or row.get('has_snapshot'))
                and action in ACTIONS and action in row.get('actions', ()))

    def _start(self, action, operation, *args, **kwargs):
        version = self.version

        def work():
            try:
                data = operation(*args, state_dir=self.state_dir, **kwargs)
            except Exception as exc:
                self.results.put((version, action, None, str(exc) or type(exc).__name__))
            else:
                self.results.put((version, action, data, ''))

        threading.Thread(target=work, daemon=True).start()

    def refresh(self):
        if not self.pending and not self.scanning:
            self.scanning = True
            self._start('', self.service.list_sessions)

    def select(self, key):
        if not self.pending and key in self.sessions:
            self.selected, self.error = key, ''

    def submit(self, action):
        if self.enabled(action):
            self.version += 1
            self.pending, self.error = action, ''
            self._start(action, self.service.send, *self.selected, action,
                        expected_session=self.current['session'])

    def receive(self):
        """忽略操作前发起、操作后才返回的旧状态查询。"""
        try:
            version, action, data, error = self.results.get_nowait()
        except queue.Empty:
            return False
        if action:
            self.pending, self.error = '', error
            if error:
                self.sessions.pop(self.selected, None)
            else:
                self.sessions[self.selected] = data
        else:
            self.scanning = False
            if version != self.version:
                return False
            self.sessions = {(r['backend'], r['kind']): r for r in data or []}
            self.scan_error = error
            # 未选定时才自动选第一项，原会话退出后绝不将操作转给其他载具。
            if self.selected is None and self.sessions:
                self.selected = next(iter(self.sessions))
        return True


def panel(service, state_dir, selected):
    try:
        import tkinter as tk
        from tkinter import font, ttk
    except ImportError as exc:
        raise RuntimeError('控制面板需要 python3-tk。无桌面环境可用 --list 查询会话。') from exc
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise RuntimeError('请确认 Tcl/Tk 安装完整且当前有图形桌面，或用 --list 和命令行操作。') from exc
    root.title('青岚 · 仿真控制')
    root.configure(bg='#f2f5f8')
    model = PanelModel(service, state_dir, selected)
    navy, teal, muted = '#123045', '#10685f', '#486075'
    head = tk.Frame(root, bg=navy, padx=22, pady=16)
    head.pack(fill='x')
    heading = font.nametofont('TkDefaultFont').copy()
    heading.configure(size=14, weight='bold')
    tk.Label(head, text='青岚   /   本机仿真', bg=navy, fg='white', font=heading).pack(side='left')
    badge = tk.Label(head, padx=12, pady=4, fg='white', bg=muted)
    badge.pack(side='right')
    body = tk.Frame(root, bg='#f2f5f8', padx=22, pady=16)
    body.pack(fill='both', expand=True)
    labels = {}
    picker = ttk.Combobox(body, state='readonly', width=32)
    picker.grid(row=0, column=0, columnspan=3, sticky='ew', padx=(0, 8))
    ttk.Button(body, text='刷新会话', command=model.refresh).grid(row=0, column=3, sticky='ew')
    summary = tk.Label(body, bg=body['bg'], fg=muted, anchor='w')
    summary.grid(row=1, column=0, columnspan=4, sticky='ew', pady=(10, 14))
    buttons = {}

    def render():
        row = model.current
        options = list(model.sessions)
        if model.selected and model.selected not in options:
            options.insert(0, model.selected)
        if list(labels.values()) != options:
            labels.clear()
            for backend, kind in options:
                labels[f'{BACKENDS.get(backend, backend)}   /   {kind}'] = (backend, kind)
            picker.configure(values=list(labels))
        picker.configure(state='disabled' if model.pending else 'readonly')
        name = next((name for name, key in labels.items() if key == model.selected), '暂无本机会话')
        if picker.get() != name:
            picker.set(name)
        state = 'busy' if model.pending else row.get('state', 'missing')
        color = {'running': teal, 'paused': '#965505', 'busy': '#285895'}.get(state, muted)
        badge.configure(text=STATES.get(state, state), bg=color)
        saved = '可用' if row.get('has_snapshot') else '未保存'
        summary.configure(text=(f"场景   {row['scene']}       ·       历史现场   {saved}"
                                if row else '请启动仿真，面板将自动查找本机会话。'))
        for action, button in buttons.items():
            enabled = model.enabled(action)
            color = teal if action in ('on', 'reset') else navy
            button.configure(state='normal' if enabled else 'disabled', bg=color if enabled else '#dfe6ed')
        message = f'正在执行{ACTIONS[model.pending]}…' if model.pending else row.get('message', '')
        error = model.scan_error or model.error
        feedback.configure(text=error or message, fg='#a12c27' if error else navy)

    def choose(_event):
        model.select(labels.get(picker.get()))
        render()

    def execute(action):
        model.submit(action)
        render()

    picker.bind('<<ComboboxSelected>>', choose)
    for i, (action, title) in enumerate(ACTIONS.items()):
        col = i % 4
        body.columnconfigure(col, weight=1, uniform='buttons')
        button = tk.Button(body, text=title, command=lambda a=action: execute(a),
                           relief='flat', fg='white', activebackground='#23596b',
                           activeforeground='white', disabledforeground='#556777', width=12, pady=10)
        button.grid(row=2 + i // 4, column=col, padx=(0, 8 if col < 3 else 0), pady=(0, 8), sticky='ew')
        buttons[action] = button
    feedback = tk.Label(body, bg='white', padx=12, pady=12, wraplength=495, justify='left', anchor='w')
    feedback.grid(row=4, column=0, columnspan=4, sticky='nsew', pady=(8, 12))
    body.rowconfigure(4, weight=1, minsize=60)
    tk.Label(body, bg=body['bg'], fg=muted, justify='left', anchor='w', wraplength=510,
             text='复位会回到出生点并重新上电。里程计归零只改变局部坐标。关闭面板不会结束仿真。'
             ).grid(row=5, column=0, columnspan=4, sticky='ew')

    def tick():
        if model.receive():
            render()
        root.after(80, tick)

    def scan():
        model.refresh()
        root.after(1000, scan)

    render()
    root.update_idletasks()
    root.minsize(root.winfo_reqwidth(), root.winfo_reqheight())
    scan()
    tick()
    root.mainloop()


def main(argv=None, service=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', nargs='?', help='启动仿真使用的机型或 dock')
    parser.add_argument('action', nargs='?', choices=('status', *ACTIONS), help='默认查询 status')
    parser.add_argument('--backend', choices=BACKENDS, default='harmonic', help='目标后端，默认 harmonic')
    parser.add_argument('--state-dir', type=Path, help='与仿真启动器相同的状态目录')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--panel', action='store_true', help='打开本机图形面板，可切换会话')
    group.add_argument('--list', action='store_true', help='列出全部活跃会话')
    parser.add_argument('--json', action='store_true', help='输出 JSON')
    args = parser.parse_intermixed_args(argv)
    if args.panel and (args.action or args.json):
        parser.error('--panel 不接受操作名或 --json')
    if args.list and args.kind:
        parser.error('--list 不接受机型')
    if not (args.kind or args.list or args.panel):
        parser.error('请指定机型或使用 --list、--panel')
    if service is None:
        from qinglan_frames import lifecycle as service
    try:
        if args.panel:
            selected = (args.backend, args.kind) if args.kind else None
            panel(service, args.state_dir, selected)
            return 0
        if args.list:
            result = service.list_sessions(state_dir=args.state_dir)
        elif args.action in (None, 'status'):
            result = service.status(args.backend, args.kind, state_dir=args.state_dir)
        else:
            result = service.send(args.backend, args.kind, args.action, state_dir=args.state_dir)
        if args.json:
            print(json.dumps(result, ensure_ascii=False, allow_nan=False))
        elif args.list:
            print('\n'.join(map(describe, result)) or '暂无活跃的本机仿真会话。')
        else:
            print(describe(result))
    except (RuntimeError, ValueError, OSError) as exc:
        print(f'本地仿真操作失败。{exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
