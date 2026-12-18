"""Launch isolated Gazebo replicas, one shared reference per course."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from whole_robot import FLAT, ROUTES
from whole_export import DURATION


def launch(root, workers):
    batches = [[] for _ in range(workers)]
    for route in sorted(ROUTES, key=DURATION.get, reverse=True):
        batch = min(batches, key=lambda b: sum(DURATION[r]+10 for r in b))
        batch.append(route)

    def worker(i):
        for route in batches[i]:
            dest = root/route
            if (dest/'compare'/f'{route}.runtime.npy').exists():
                continue
            dest.mkdir(parents=True, exist_ok=True)
            args = [sys.executable, '-B', str(Path(__file__).with_name('run.py')), str(dest),
                    'compare', '--terrain', 'state', '--sync-mpc', '--compare-unified',
                    '--domain', str(150+4*i), '--seed', '42',
                    '--routes' if route in FLAT else '--stress', route]
            with (dest/'capture.log').open('w') as f:
                result = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
            print(route, result.returncode, flush=True)
            result.check_returncode()
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(worker, range(workers)))


if __name__ == '__main__':
    launch(Path(sys.argv[1]), int(sys.argv[2]))
