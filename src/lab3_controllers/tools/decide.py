#!/usr/bin/env python3
"""What do the logged runs say? The rules are fixed here BEFORE the runs, so the winner is not chosen by taste.

    python3 decide.py [logbook folder]        (bash robot.sh decide)

Heading (runs of "robot.sh pid"): a candidate QUALIFIES if it made at least 6 pi/2 turns, none aborted, ALL under 1 deg.
Among those: smallest WORST error; within 0.10 deg of the best worst they are tied -> smallest mean error; within 0.05 deg ->
shortest mean time. A tie after one series means: run it again (--repeat 2).
Paths: per shape, controller and look-ahead: mean of rms and worst max; a winner is named only with 3 or more runs each.
"""
import collections
import csv
import json
import os
import sys

WORST_TIE, MEAN_TIE, MIN_TURNS, MIN_PATH_RUNS = 0.10, 0.05, 6, 3


def read(path):
    if not os.path.exists(path):
        return []
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def heading_table(rows):
    """-> {candidate: dict} over every pi/2 turn of every comparison series."""
    groups = collections.defaultdict(list)
    for r in rows:
        if r.get('note') == 'pi/2' and r.get('profile', '').startswith('candidate '):
            groups[r['profile'].split(' ', 1)[1]].append(r)
    out = {}
    for name, items in groups.items():
        done = [r for r in items if not r['status'].startswith('ABORT')]
        errors = [abs(float(r['error'])) for r in done]
        times = [float(r['time_s']) for r in done if r['time_s']]
        out[name] = dict(turns=len(items), aborted=len(items) - len(done), under1=sum(e < 1.0 for e in errors),
                         mean=sum(errors) / len(errors) if errors else None, worst=max(errors) if errors else None,
                         time=sum(times) / len(times) if times else None,
                         sessions=sorted({r['session'] for r in items}))
    return out


def heading_winner(table):
    """-> (winner or None, sentence)."""
    ok = {k: v for k, v in table.items() if v['turns'] >= MIN_TURNS and v['aborted'] == 0 and v['under1'] == v['turns']}
    if not ok:
        return None, 'no candidate qualifies yet (at least 6 pi/2 turns, none aborted, all under 1 deg)'
    best_worst = min(v['worst'] for v in ok.values())
    tied = {k: v for k, v in ok.items() if v['worst'] <= best_worst + WORST_TIE}
    if len(tied) == 1:
        name = next(iter(tied))
        return name, f'{name}: smallest worst error ({tied[name]["worst"]:.2f} deg), clear by more than {WORST_TIE} deg'
    best_mean = min(v['mean'] for v in tied.values())
    close = {k: v for k, v in tied.items() if v['mean'] <= best_mean + MEAN_TIE}
    if len(close) == 1:
        name = next(iter(close))
        return name, f'{name}: worst errors tied ({", ".join(sorted(tied))}); it has the clearly smallest mean ({close[name]["mean"]:.2f} deg)'
    name = min(close, key=lambda k: close[k]['time'] or 1e9)
    return name, (f'PROVISIONAL {name}: {", ".join(sorted(close))} are tied in accuracy (differences below what one series can '
                  f'resolve); {name} is the fastest. Run the tied ones again before claiming a winner.')


def path_table(rows):
    groups = collections.defaultdict(list)
    for r in rows:
        label = r['controller'] + (f" [{r['note']}]" if r.get('note', '').startswith('lookahead') else '')
        groups[(r['shape'], label)].append(r)
    out = {}
    for key, items in groups.items():
        done = [r for r in items if r['status'] == 'COMPLETE']
        if done:
            out[key] = dict(runs=len(items), complete=len(done), rms=sum(float(r['rms_cm']) for r in done) / len(done),
                            worst=max(float(r['max_cm']) for r in done), end=sum(float(r['end_cm']) for r in done) / len(done),
                            deg=max(float(r['end_deg']) for r in done), time=sum(float(r['time_s']) for r in done) / len(done))
    return out


def report(folder):
    lines = []
    heading = heading_table(read(os.path.join(folder, 'logbook.csv')))
    lines.append('HEADING comparison (pi/2 turns of "robot.sh pid", all series pooled)')
    if heading:
        lines.append(f'  {"candidate":10} {"turns":>5} {"under 1":>8} {"mean":>6} {"worst":>6} {"time s":>7} {"aborted":>8}  series')
        for k, v in sorted(heading.items(), key=lambda kv: (kv[1]['worst'] is None, kv[1]['worst'])):
            lines.append(f'  {k:10} {v["turns"]:>5} {v["under1"]:>5}/{v["turns"]:<2} {v["mean"] or 0:6.2f} {v["worst"] or 0:6.2f} '
                         f'{v["time"] or 0:7.1f} {v["aborted"]:>8}  {", ".join(v["sessions"])}')
        lines.append('  -> ' + heading_winner(heading)[1])
    else:
        lines.append('  no comparison runs yet')
    paths = path_table(read(os.path.join(folder, 'paths.csv')))
    lines.append('\nPATHS (completed runs, steering position; cm)')
    shapes = sorted({s for s, _ in paths})
    for shape in shapes:
        entries = sorted(((k[1], v) for k, v in paths.items() if k[0] == shape), key=lambda kv: kv[1]['rms'])
        for name, v in entries:
            lines.append(f'  {shape:11} {name:30} {v["complete"]}/{v["runs"]} runs  rms {v["rms"]:.2f}  worst {v["worst"]:.2f}  '
                         f'end {v["end"]:.2f}  heading <= {v["deg"]:.2f} deg  {v["time"]:.0f} s')
        enough = [e for e in entries if e[1]['complete'] >= MIN_PATH_RUNS]
        lines.append(f'  {shape:11} -> ' + (f'best rms: {enough[0][0]}' if len(enough) >= 2 else
                                            f'no winner yet: {MIN_PATH_RUNS} completed runs of at least two are needed'))
    text = '\n'.join(lines)
    with open(os.path.join(folder, 'decision.txt'), 'w', encoding='utf-8') as f:
        f.write(text + '\n')
    return text


if __name__ == '__main__':
    where = sys.argv[1] if len(sys.argv) > 1 else (os.environ.get('ROBOT_LOGBOOK') or os.path.expanduser('~/robot_logbook'))
    print(report(where))
