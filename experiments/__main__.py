"""Run the experiments: python -m experiments <name> [<name> ...], all of them without names.

Every experiment prints a table and saves its figure and the table (summary.txt) in
results/<name>/. About 40 s in all, without Swift.
"""

import sys
from importlib import import_module

from experiments import RESULTS

NAMES = ('gain', 'feedforward', 'damping', 'noise')


def main(names):
    for name in names:
        if name not in NAMES:
            print(f'unknown experiment {name!r}, choose among: {", ".join(NAMES)}')
            return False
    if not names:
        names = NAMES
    for name in names:
        lines = import_module(f'experiments.{name}').run()
        text = '\n'.join(lines)
        print(text + '\n')
        (RESULTS / name / 'summary.txt').write_text(text + '\n')
    return True


if __name__ == '__main__':
    if not main(sys.argv[1:]):
        raise SystemExit(1)
