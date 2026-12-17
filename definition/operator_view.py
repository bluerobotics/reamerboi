"""
ReamerBoi operator view: full-screen job status for operators.

The app supplies the window and the big Run / Hold / Reset buttons (Run starts whatever
script is loaded in the editor, i.e. run_job.breq). This module adds the content below them.
"""
import time
import tkinter as tk

from src import theme

DEVICE = 'reamerboi'
READOUTS = [
    ('Z POSITION', 'z_pos'),
    ('SPINDLE', 'spindle_rpm'),
    ('Z TORQUE', 'z_torque'),
    ('SPINDLE TORQUE', 'spindle_torque'),
]


def _var(refs, name):
    return refs.setdefault(name, tk.StringVar(value='---'))


def _error_text(status_text):
    """Turn the app's status line into a short operator message, or '' if it isn't an error."""
    for marker in ('_ERROR:', '_WARNING:', 'ERROR:', 'WARNING:'):
        if marker in status_text:
            text = status_text.split(marker)[-1]
            return text.split(' - Script held')[0].strip()
    return ''


def create_operator_view(parent, shared_gui_refs, view_id=None):
    bg = theme.BG_COLOR

    result_var = tk.StringVar(value='READY')
    result_label = tk.Label(parent, textvariable=result_var, font=(theme.FONT_FAMILY, 150, 'bold'),
                            fg=theme.COMMENT_COLOR, bg=bg)
    result_label.pack(pady=(10, 0))

    message_var = tk.StringVar(value='')
    tk.Label(parent, textvariable=message_var, font=(theme.FONT_FAMILY, 24), fg=theme.ERROR_RED,
             bg=bg).pack(pady=(0, 30))

    readouts = tk.Frame(parent, bg=bg)
    readouts.pack()
    value_labels = {}
    for col, (title, key) in enumerate(READOUTS):
        tk.Label(readouts, text=title, font=(theme.FONT_FAMILY, 18, 'bold'), fg=theme.COMMENT_COLOR,
                 bg=bg).grid(row=0, column=col, padx=40)
        value_labels[key] = tk.Label(readouts, textvariable=_var(shared_gui_refs, f'{DEVICE}_{key}_var'),
                                     font=(theme.FONT_FAMILY, 40, 'bold'), fg=theme.FG_COLOR, bg=bg)
        value_labels[key].grid(row=1, column=col, padx=40)

    info_var = tk.StringVar(value='')
    tk.Label(parent, textvariable=info_var, font=(theme.FONT_FAMILY, 20), fg=theme.COMMENT_COLOR,
             bg=bg).pack(pady=(40, 0))

    homed_var = _var(shared_gui_refs, f'{DEVICE}_homed_var')
    state_var = _var(shared_gui_refs, f'{DEVICE}_state_var')
    conn_var = _var(shared_gui_refs, f'status_var_{DEVICE}')
    bypass_var = _var(shared_gui_refs, f'{DEVICE}_curtain_bypass_var')

    def curtain_bypassed():
        try:
            return float(bypass_var.get().split()[0]) > 0
        except (ValueError, IndexError):
            return False

    cycle = {'start': None, 'elapsed': None, 'parts': 0, 'was_running': False}

    def show(text, color):
        result_var.set(text)
        result_label.config(fg=color)

    def poll():
        if not parent.winfo_exists():
            return
        runner = shared_gui_refs.get('script_runner')
        running = bool(runner and runner.is_running)
        errored = bool(runner and (runner.is_held or getattr(runner, 'had_errors', False)))
        status_var = shared_gui_refs.get('status_var')
        status_text = status_var.get() if status_var else ''

        if running and not cycle['was_running']:
            cycle['start'] = time.time()
            message_var.set('')
        if cycle['start'] is not None and running and not errored:
            cycle['elapsed'] = time.time() - cycle['start']

        if running and errored:
            show('FAIL', theme.ERROR_RED)
        elif running and status_text.startswith('Paused'):
            show('HOLD', theme.WARNING_YELLOW)
        elif running:
            show('RUNNING', theme.BUSY_BLUE)
        elif cycle['was_running'] and 'reset' not in status_text.lower():
            # Reset clears the runner's error flags before stopping it, so it's excluded above
            if errored:
                show('FAIL', theme.ERROR_RED)
            else:
                show('PASS', theme.SUCCESS_GREEN)
                cycle['parts'] += 1
        elif 'reset' in status_text.lower():
            show('READY', theme.COMMENT_COLOR)
            message_var.set('')
        cycle['was_running'] = running

        error = _error_text(status_text)
        if state_var.get() == 'estop':
            message_var.set('LIGHT CURTAIN E-STOP - clear the area, then press Reset')
        elif error:
            message_var.set(error)
        elif 'Disconnected' in conn_var.get() or conn_var.get() == '---':
            message_var.set('Machine not connected')
        elif curtain_bypassed():
            message_var.set('LIGHT CURTAIN BYPASSED - keep hands clear')
        elif result_var.get() in ('READY', 'RUNNING', 'PASS'):
            message_var.set('')

        # Grey out Z when the firmware says its position can't be trusted
        known = homed_var.get() == 'homed'
        value_labels['z_pos'].config(fg=theme.FG_COLOR if known else theme.COMMENT_COLOR)

        elapsed = cycle['elapsed']
        cycle_text = f'{int(elapsed // 60):02d}:{int(elapsed % 60):02d}' if elapsed is not None else '--:--'
        z_text = '' if known else '   (Z not homed)'
        info_var.set(f"Cycle {cycle_text}   Parts {cycle['parts']}   Machine {state_var.get()}{z_text}")

        parent.after(100, poll)

    poll()
