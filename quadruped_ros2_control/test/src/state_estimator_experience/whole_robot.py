"""Independent closed-loop runs. One fresh Gazebo instance per algorithm and course."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import subprocess
import sys
import datetime
import queue

METHODS=dict(zip(['KF','ESKF','InEKF','IterEKF','UKF','ESKF-MEAN','OPESKF','ESKF+STA','OPESKF+STA'],
                 ['linear_kalman','enhanced_eskf','invariant_ekf','iterated_ekf','ukf','eskf_mean','opeskf','enhanced_eskf','opeskf']))
FLAT=['straight','left','right','circle','curve']
ROUTES=FLAT+['slippery','friction','payload','imu','uneven','push']
def mode(name):
    return 'kf' if name=='KF' else 'sta' if '+' in name else 'eskf'

def launch(root,workers):
    tasks=queue.Queue()
    for course in ['friction','curve','uneven','straight','circle','left','right','slippery','payload','imu','push']:
        for name in METHODS:
            if not (root/name/course/mode(name)/(course+'.npy')).exists():
                tasks.put((name,course))
    def worker(i):
        while True:
            try: name,course=tasks.get_nowait()
            except queue.Empty: return
            dest=root/name/course
            if dest.exists():
                dest.rename(dest.with_name(course+'.failed.'+datetime.datetime.now().strftime('%H%M%S')))
            dest.mkdir(parents=True)
            cmd=[sys.executable,'-B',str(Path(__file__).with_name('run.py')),str(dest),mode(name),
                 '--terrain','state','--paper-routes','--sync-mpc','--domain',str(100+4*i),'--seed','42']
            if name!='KF':cmd+=['--unified',METHODS[name]]
            cmd+=['--routes' if course in FLAT else '--stress',course]
            with (dest/'capture.log').open('w') as f:
                code=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT).returncode
            print(datetime.datetime.now(),i,name,course,code,flush=True)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(worker,range(workers)))

if __name__=='__main__':
    launch(Path(sys.argv[1]),int(sys.argv[2]))
