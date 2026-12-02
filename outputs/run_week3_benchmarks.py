#!/usr/bin/env python3
"""Host runner: real Gazebo runs, isolated ROS/IGN domains, saved evaluation outputs."""
import argparse
import datetime
import json
import subprocess
import time
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--only',help='Run one ID, e.g. a_normal_1, or dropout')
    args=parser.parse_args()
    root=Path(__file__).resolve().parent.parent
    plan=json.loads((root/'src/up_week3/config/benchmark_runs.json').read_text())
    plan.append({'run_id':'dropout','maze':'a','lighting':'normal','x':-5.,'y':-5.,'yaw':0.,'dropout':True})
    if args.only:
        plan=[r for r in plan if r['run_id']==args.only]
        if not plan:parser.error('Unknown run ID')
    destination=root/'work/benchmarks'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    destination.mkdir(parents=True)
    container='upauv-perf'
    remote='/tmp/week3_benchmarks/'+destination.name
    def docker(*cmd,**kw):return subprocess.run(['docker',*cmd],check=True,**kw)
    for number,run in enumerate(plan):
        name=run['run_id'];folder=destination/name;folder.mkdir()
        print('Starting',name,flush=True)
        docker('restart',container,timeout=60)
        if number==0:
            docker('cp',str(root/'src/up_week3')+'/.',container+':/upauv_assignment/src/up_week3/',timeout=60)
            with (destination/'build.log').open('w') as log:
                try:docker('exec',container,'bash','-lc','cd /upauv_assignment && source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select up_week3',stdout=log,stderr=subprocess.STDOUT,timeout=300)
                except Exception:
                    print((destination/'build.log').read_text());raise
        command=('source /opt/ros/humble/setup.bash && source /upauv_assignment/install/setup.bash && '
                 f'export ROS_DOMAIN_ID={80+number} IGN_PARTITION=week3_benchmark_{number} && '
                 f'exec ros2 launch up_week3 week3.launch.py maze:={run["maze"]} lighting:={run["lighting"]} '
                 f'x:={run["x"]} y:={run["y"]} yaw:={run["yaw"]} evaluate:=true '
                 f'run_id:={name} evaluation_dir:={remote} dropout:={str(run["dropout"]).lower()}')
        with (folder/'launch.log').open('w') as log:
            proc=subprocess.Popen(['docker','exec',container,'bash','-lc',command],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            start=time.monotonic();finished=False
            try:
                while time.monotonic()-start<1500:
                    check=subprocess.run(['docker','exec',container,'test','-f',remote+'/'+name+'/result.json'],capture_output=True,timeout=10)
                    if check.returncode==0:finished=True;break
                    if proc.poll() is not None:break
                    time.sleep(5)
            except KeyboardInterrupt:
                print('Interrupted. Partial evaluator files will be copied.',flush=True)
                subprocess.run(['docker','cp',container+':'+remote+'/'+name+'/.',str(folder)],timeout=30)
                raise
            subprocess.run(['docker','cp',container+':'+remote+'/'+name+'/.',str(folder)],timeout=30)
            if finished:
                result=json.loads((folder/'result.json').read_text());print(name,'success=',result['success'],'collisions=',result['collision_count'],flush=True)
            else:
                (folder/'runner_failure.json').write_text(json.dumps({'reason':'launch exit or 1500 wall-second timeout','run':run}))
                print(name,'incomplete: inspect launch.log',flush=True)
    (destination/'run_plan.json').write_text(json.dumps(plan,indent=2))
    print('DONE:',destination,flush=True)
    print('The final Gazebo instance remains open. Plot baseline runs separately from dropout.',flush=True)

if __name__=='__main__':main()
