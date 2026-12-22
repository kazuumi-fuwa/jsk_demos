#!/usr/bin/env python3
"""Fallback after a failed or interrupted --execute run of g1_spread_sequence.py.

What already happened before this is called:
  * an accepted MoveIt/hand/arm goal was cancelled (CornerReach.action, SafePose._send);
  * a script walk sent zero velocity (BaseWalker stops on every exit path).
The robot therefore HOLDS its current pose. Nothing moves automatically here:
the operator picks one recovery step, each with its own typed confirmation and
the usual checks, and HOLD (Enter) leaves everything as it is.

  HOLD       exit; print the manual commands (default)
  RELEASE    open both hands / confirm the cloth was detached
  RETRACE    retrace the executed stage endpoints back to the start pose
  SAFE POSE  path-checked straight joint move to safe pose 0 (hands close first)

A failure.json with the error, last record and cloth state is written to the log.
The pure helpers are unit tested offline.
"""
import json
import time
import traceback

CHOICES = ('HOLD', 'RELEASE', 'RETRACE', 'SAFE POSE')


def available(holding, history_len, phase_executed):
    """Recovery steps that make sense now. holding: True/False/None (unknown)."""
    out = ['HOLD']
    if holding is not False:
        out.append('RELEASE')
    if phase_executed and history_len >= 2:
        out.append('RETRACE')
    out.append('SAFE POSE')
    return out


def parse_choice(text, options):
    choice = ' '.join(text.strip().upper().split()) or 'HOLD'
    if choice not in options:
        raise ValueError(f'Choose one of {", ".join(options)}')
    return choice


def failure_report(exc, records, holding, log_dir):
    return {
        'time': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'error_type': type(exc).__name__,
        'error': str(exc),
        'traceback': traceback.format_exception(type(exc), exc, exc.__traceback__)[-6:],
        'last_record': records[-1] if records else None,
        'holding_cloth': holding,
        'log_dir': str(log_dir) if log_dir else None,
    }


def manual_help(log_dir, mode):
    return '\n'.join([
        'Robot holds its pose. Manual options (run from scripts/fuwa):',
        '  python3 motion/g1_hand_control.py --hand left --action open --execute   # and --hand right',
        f'  python3 motion/g1_spread_sequence.py --mode {mode} --execute --return-from {log_dir} '
        '--near-m <measured>',
        f'  python3 motion/g1_safe_pose.py --mode {mode} --execute',
        'If anything looks wrong physically, use the emergency stop first.'])


def update_table(session, ask):
    """The table pose may be stale (e.g. a walk was interrupted): let the operator re-measure."""
    from g1_measured_spread import MAX_TABLE_YAW_RAD, MAX_TABLE_Y_M, parse_table_input
    t = session.cfg['measured_table']
    near, y, yaw = t['near_edge_distance_m'], t['table_center_y_m'], t.get('yaw_rad', 0.)
    if abs(y) > MAX_TABLE_Y_M or abs(yaw) > MAX_TABLE_YAW_RAD:
        print('WARNING: the robot does not face the table (--fetch). The collision check uses the table and '
              'stand where the commanded motion predicts them; compare with RViz.', flush=True)
        return
    text = ask(f'Current measured near_m [y_m [yaw_rad]] of the table (Enter keeps {near:.3f} m):')
    if text:
        near, y, yaw = parse_table_input(text, near, y, yaw, True, (-1., 1.))
        session.set_table(near, y, yaw)


def recover(session, history, exc, ask=None):
    """Interactive fallback; returns the list of executed recovery steps."""
    from g1_measured_spread import ask as ros_ask, run_return, run_safe_pose_now
    from cloth_pick_stages import release_cloth
    from short_words import SafeRequested
    ask = ask or (lambda prompt: ros_ask(session.node, prompt, menu=True))
    asked_safe = isinstance(exc, SafeRequested)     # safe typed during the run: go there without the menu
    holding = getattr(session, 'holding', None)
    log_dir = session.log_dir
    report = failure_report(exc, session.records, holding, log_dir)
    if log_dir:
        (log_dir / 'failure.json').write_text(json.dumps(report, indent=2))
    mode = session.execute
    print('\n=== STOPPED: ' + f'{report["error_type"]}: {report["error"]}', flush=True)
    print('Active goals were cancelled and walking stopped; the robot holds its pose. '
          f'Cloth held: {"unknown" if holding is None else holding}.', flush=True)
    done = []
    while True:
        options = available(getattr(session, 'holding', None), len(history), bool(session.records))
        by_word = asked_safe
        try:
            text = 'SAFE POSE' if asked_safe else ask('Recovery: ' + ' / '.join(options) + ' (Enter = HOLD; short: open / back / safe):')
        except RuntimeError as err:  # no terminal / ROS down: never move
            print(f'No recovery input ({err}).', flush=True)
            text = 'HOLD'
        asked_safe = False
        try:
            choice = parse_choice(text, options)
        except ValueError as err:
            print(err, flush=True)
            continue
        if choice == 'HOLD':
            print(manual_help(log_dir, mode), flush=True)
            return done
        try:
            if choice == 'RELEASE':
                release_cloth(session)
            elif choice == 'RETRACE':
                update_table(session, ask)
                state, waist = session.fresh()
                run_return(session, state, waist, history)
            else:
                if getattr(session, 'holding', None) is not False:
                    print('WARNING: the cloth may still be held; safe pose closes the hands and swings '
                          'the arms. RELEASE first unless that is intended.', flush=True)
                run_safe_pose_now(session)
            done.append(choice)
            session.record(name='RECOVERY', step=choice)
            print(f'Recovery step {choice} finished.', flush=True)
            if by_word:
                return done
        except SafeRequested:      # typed while going back
            asked_safe = True
        except (Exception, KeyboardInterrupt) as err:  # stay in the menu, robot holds
            print(f'Recovery step {choice} failed: {type(err).__name__}: {err}. Robot holds its pose.',
                  flush=True)
