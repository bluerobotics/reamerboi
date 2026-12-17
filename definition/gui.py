import tkinter as tk
from tkinter import ttk

from src import theme

DEVICE = 'reamerboi'
FIELDS = [
    ('State', 'state'),
    ('Homed', 'homed'),
    ('Z motor', 'z_enabled'),
    ('Home sensor', 'home_sensor'),
    ('Light curtain', 'light_curtain'),
    ('Z', 'z_pos'),
    ('Z torque', 'z_torque'),
    ('Spindle', 'spindle_rpm'),
    ('Spindle torque', 'spindle_torque'),
    ('Loop time', 'loop_ms'),
]
JOG_STEPS_MM = ('0.1', '1', '5', '10')


def get_gui_variable_names():
    return [f'status_var_{DEVICE}'] + [f'{DEVICE}_{key}_var' for _, key in FIELDS]


def _entry(parent, var, width=6):
    return tk.Entry(parent, textvariable=var, width=width, justify='right', bg=theme.WIDGET_BG, fg=theme.FG_COLOR,
                    insertbackground=theme.FG_COLOR, relief='flat', highlightthickness=1,
                    highlightbackground=theme.SECONDARY_ACCENT, highlightcolor=theme.PRIMARY_ACCENT)


def create_gui_components(parent, shared_gui_refs):
    for name in get_gui_variable_names():
        shared_gui_refs.setdefault(name, tk.StringVar(value='---'))

    outer = ttk.Frame(parent, style='CardBorder.TFrame', padding=1)
    card = ttk.Frame(outer, style='Card.TFrame', padding=10)
    card.pack(fill='x', expand=True)

    header = ttk.Frame(card, style='Card.TFrame')
    header.pack(fill='x')
    ttk.Label(header, text=DEVICE, font=theme.FONT_LARGE_BOLD, foreground=theme.DEVICE_COLOR,
              style='Subtle.TLabel').pack(side=tk.LEFT)
    ttk.Label(header, textvariable=shared_gui_refs[f'status_var_{DEVICE}'], font=theme.FONT_SMALL,
              style='Subtle.TLabel').pack(side=tk.RIGHT)

    rows = ttk.Frame(card, style='Card.TFrame')
    rows.pack(fill='x', pady=(5, 0))
    rows.grid_columnconfigure(1, weight=1)
    for row, (label, key) in enumerate(FIELDS):
        ttk.Label(rows, text=label, style='Subtle.TLabel').grid(row=row, column=0, sticky='w', padx=(0, 10))
        ttk.Label(rows, textvariable=shared_gui_refs[f'{DEVICE}_{key}_var'], font=theme.FONT_BOLD,
                  style='Subtle.TLabel').grid(row=row, column=1, sticky='e')

    # ---- Manual control ----
    message_var = tk.StringVar(value='')

    def job_running():
        runner = shared_gui_refs.get('script_runner')
        return bool(runner and runner.is_running)

    def send(command):
        if job_running():
            message_var.set('Job running - manual control locked')
            return
        sender = shared_gui_refs.get('command_funcs', {}).get(f'send_{DEVICE}')
        if not sender:
            message_var.set('Not connected')
            return
        message_var.set('')
        sender(command)

    def number(var, name):
        try:
            return float(var.get())
        except ValueError:
            message_var.set(f'{name} must be a number')
            return None

    def stop():
        # During a job, stop through the app's Reset so the script doesn't wait on a cancelled move.
        handle_reset = shared_gui_refs.get('script_controls', {}).get('handle_reset')
        if job_running() and handle_reset:
            handle_reset()
            return
        sender = shared_gui_refs.get('command_funcs', {}).get(f'send_{DEVICE}')
        if sender:
            sender('cancel')

    step_var = tk.StringVar(value='1')
    speed_var = tk.StringVar(value='10')
    goto_var = tk.StringVar(value='')
    rpm_var = tk.StringVar(value='800')

    def jog(direction):
        step, speed = number(step_var, 'Step'), number(speed_var, 'Speed')
        if step is not None and speed is not None:
            send(f'jog_z {direction * step:g} {speed:g}')

    def go_to():
        position, speed = number(goto_var, 'Position'), number(speed_var, 'Speed')
        if position is not None and speed is not None:
            send(f'move_z {position:g} {speed:g}')

    def spindle_on():
        rpm = number(rpm_var, 'RPM')
        if rpm is not None:
            send(f'spindle_on {rpm:g}')

    ttk.Separator(card).pack(fill='x', pady=(8, 4))
    ttk.Label(card, text='Manual', font=theme.FONT_BOLD, style='Subtle.TLabel').pack(anchor='w')

    manual = ttk.Frame(card, style='Card.TFrame')
    manual.pack(fill='x', pady=(4, 0))
    for col in (1, 2, 3):
        manual.grid_columnconfigure(col, weight=1)

    def label(text, row):
        ttk.Label(manual, text=text, style='Subtle.TLabel').grid(row=row, column=0, sticky='w', padx=(0, 6), pady=2)

    label('Jog Z', 0)
    ttk.Button(manual, text='▲ Up', command=lambda: jog(-1)).grid(row=0, column=1, sticky='ew', padx=2)
    tk.Spinbox(manual, values=JOG_STEPS_MM, textvariable=step_var, width=5, state='readonly', justify='right',
               readonlybackground=theme.WIDGET_BG, fg=theme.FG_COLOR, buttonbackground=theme.WIDGET_BG,
               relief='flat').grid(row=0, column=2, sticky='ew', padx=2)
    ttk.Button(manual, text='▼ Down', command=lambda: jog(1)).grid(row=0, column=3, sticky='ew', padx=2)
    step_var.set('1')

    label('Speed mm/s', 1)
    _entry(manual, speed_var).grid(row=1, column=1, sticky='ew', padx=2)

    label('Go to Z mm', 2)
    _entry(manual, goto_var).grid(row=2, column=1, sticky='ew', padx=2)
    ttk.Button(manual, text='Go', command=go_to).grid(row=2, column=2, sticky='ew', padx=2)

    label('Spindle rpm', 3)
    _entry(manual, rpm_var).grid(row=3, column=1, sticky='ew', padx=2)
    ttk.Button(manual, text='On', command=spindle_on).grid(row=3, column=2, sticky='ew', padx=2)
    ttk.Button(manual, text='Off', command=lambda: send('spindle_off')).grid(row=3, column=3, sticky='ew', padx=2)

    actions = ttk.Frame(card, style='Card.TFrame')
    actions.pack(fill='x', pady=(6, 0))
    ttk.Button(actions, text='Home', command=lambda: send('home')).grid(row=0, column=0, sticky='ew', padx=2)
    ttk.Button(actions, text='Idle Z', command=lambda: send('idle_z')).grid(row=0, column=1, sticky='ew', padx=2)
    tk.Button(actions, text='STOP', command=stop, font=theme.FONT_BOLD, bg=theme.ERROR_RED, fg='black',
              activebackground=theme.PRESSED_RED, relief='raised').grid(row=0, column=2, sticky='ew', padx=2)
    for col in range(3):
        actions.grid_columnconfigure(col, weight=1)

    ttk.Label(card, textvariable=message_var, font=theme.FONT_SMALL, foreground=theme.WARNING_YELLOW,
              style='Subtle.TLabel').pack(anchor='w', pady=(4, 0))

    shared_gui_refs[f'{DEVICE}_panel'] = outer
    return outer
