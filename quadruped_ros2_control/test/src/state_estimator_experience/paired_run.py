"""Run one isolated simulation per route. Each packet contains all eight methods."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from datetime import datetime
import math
import stress
import subprocess
import sys

ROUTES = dict(straight=(35, 15), left=(35, 10), right=(30, 10),
              circle=(42, 5*math.pi), curve=(90, 30), slippery=(40, 16))
ROUTES.update(dict.fromkeys(stress.CASES, (16, 5.6)))
DURATION = {name: settings[0] for name, settings in ROUTES.items()}


def launch(root, workers, seed, routes):
    batches = [[] for _ in range(workers)]
    for route in sorted(routes, key=DURATION.get, reverse=True):
        batch = min(batches, key=lambda b: sum(DURATION[r]+10 for r in b))
        batch.append(route)

    def worker(i):
        for route in batches[i]:
            dest = root/route
            dest.mkdir(parents=True)
            args = [sys.executable, '-B', str(Path(__file__).with_name('run.py')), str(dest),
                    route, '--domain', str(153+4*i), '--seed', str(seed)]
            with (dest/'capture.log').open('w') as f:
                result = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
            print(route, result.returncode, flush=True)
            result.check_returncode()

    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(worker, range(workers)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, nargs='?',
                        default=Path(__file__).resolve().parent/'data'/datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    parser.add_argument('workers', type=int, choices=range(1, len(ROUTES)+1))
    parser.add_argument('--seed', type=int, default=114)
    parser.add_argument('--routes', nargs='+', choices=DURATION, default=list(DURATION))
    args = parser.parse_args()
    print(args.root.resolve(), flush=True)
    launch(args.root, args.workers, args.seed, args.routes)
