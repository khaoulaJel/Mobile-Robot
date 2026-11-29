#!/usr/bin/env python3
"""How far apart are the laptop's clock and the robot's? Measured directly over one ssh connection (no internet needed).
Read only.   bash robot.sh clock"""
import os
import re
import subprocess
import sys
import time

REMOTE = "python3 -u -c 'import sys,time\nfor line in sys.stdin: print(time.time(), flush=True)'"


def measure(command, samples=25):
    """-> (seconds the other clock is AHEAD of this one, round trip of the best sample). The shortest round trip is the
    most exact: its error is at most half of it."""
    p = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    best = None
    try:
        for _ in range(samples):
            t0 = time.time()
            p.stdin.write('x\n')
            p.stdin.flush()
            line = p.stdout.readline()
            t1 = time.time()
            if not line:
                raise RuntimeError('the connection to the robot closed')
            offset, trip = float(line) - (t0 + t1) / 2, t1 - t0
            if best is None or trip < best[1]:
                best = (offset, trip)
            time.sleep(0.05)
    finally:
        p.stdin.close()
        p.terminate()
    return best


def main():
    home = os.path.expanduser('~')
    with open(os.path.join(home, 'cdds.xml')) as f:
        pi = re.findall(r'Peer address="([0-9.]+)"', f.read())[0]
    try:
        with open(os.path.join(home, 'robot_user')) as f:
            user = f.read().strip() or 'ubuntu'
    except OSError:
        user = 'ubuntu'
    offset, trip = measure(['ssh', '-i', os.path.join(home, '.ssh', 'robot_key'), '-o', 'BatchMode=yes', '-o',
                            'ConnectTimeout=8', f'{user}@{pi}', REMOTE])
    print(f'robot clock is {offset:+.3f} s compared with the laptop (+ = robot ahead), exact to about {trip / 2:.3f} s')
    if abs(offset) <= 0.15:
        print('clocks agree (needed: within 0.15 s)')
        return 0
    print('clocks do NOT agree. To set the laptop (WSL) clock to the robot\'s:')
    print(f'  sudo -v && sudo date -s "@$(python3 -c "import time; print(time.time() + {offset:.3f})")"')
    return 1


if __name__ == '__main__':
    sys.exit(main())
