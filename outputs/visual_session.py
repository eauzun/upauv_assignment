#!/usr/bin/env python3
"""Host entry point for one clean, isolated Gazebo/RViz session and its status."""
import argparse
import datetime
import json
import os
from pathlib import Path
import secrets
import shlex
import subprocess
import time

PROBE = '''import time,os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray
rclpy.init()
node=Node('week3_status_probe')
print('Effective ROS_DOMAIN_ID:',os.environ.get('ROS_DOMAIN_ID','0'),flush=True)
values=[]
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
sub=node.create_subscription(Bool,'/mission/complete',lambda m:values.append(m.data),qos)
samples=[]
def detection(message):
    samples.append((time.monotonic(), message.header.stamp.sec+message.header.stamp.nanosec*1e-9, bool(message.detections)))
det_sub=node.create_subscription(Detection2DArray,'/vision/detections',detection,QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE))
started=time.monotonic()
end=started+12
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.1)
for topic in ('/clock','/tf','/cmd_vel','/odometry/filtered','/mission/complete'):
    pubs=node.get_publishers_info_by_topic(topic)
    print(topic, 'publishers=',len(pubs),'nodes=',[p.node_name for p in pubs])
if len(samples)>1:
    elapsed=samples[-1][0]-samples[0][0]
    gap=max(b[1]-a[1] for a,b in zip(samples,samples[1:]))
    print('Detection delivery: %.2f Hz wall, max stamp gap %.3f s, valid %d/%d' % ((len(samples)-1)/max(elapsed,.001),gap,sum(item[2] for item in samples),len(samples)))
else:
    print('Detection delivery: fewer than two messages in 12 seconds')
print('MISSION COMPLETE:',values[-1] if values else 'NO MESSAGE: session stopped or discovery failed')
node.destroy_node()
rclpy.shutdown()
'''


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--status',action='store_true')
    parser.add_argument('--maze',choices=['a','b'],default='a')
    parser.add_argument('--lighting',choices=['normal','dim'],default='normal')
    args=parser.parse_args()
    root=Path(__file__).resolve().parent.parent
    saved=root/'work/visual_session.json'
    container='upauv-perf'
    env='source /opt/ros/humble/setup.bash && source /upauv_assignment/install/setup.bash && '
    def docker(*cmd,**kw):return subprocess.run(['docker',*cmd],check=True,**kw)
    if args.status:
        if not saved.exists():parser.error('No session metadata. Start this helper first.')
        config=json.loads(saved.read_text())
        print('Session:',config['run_id'],'ROS_DOMAIN_ID=',config['domain'],flush=True)
        docker('exec','-e','ROS_DOMAIN_ID='+str(config['domain']),container,'bash','-lc',
               env+'export ROS_DOMAIN_ID='+str(config['domain'])+' && exec python3 -c '+shlex.quote(PROBE),timeout=25)
        return
    if not os.environ.get('DISPLAY'):parser.error('Run from the Ubuntu graphical HOST terminal; DISPLAY is missing.')
    run_id='visual_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    folder=root/'work/visual_runs'/run_id;folder.mkdir(parents=True)
    domain=90+secrets.randbelow(10)
    partition='week3_'+run_id
    # Grant access to the local container root, not all X clients.
    subprocess.run(['xhost','+si:localuser:root'],check=True)
    docker('restart',container,timeout=60)
    for package in ('up_week2','up_week3'):
        docker('cp',str(root/'src'/package)+'/.',container+':/upauv_assignment/src/'+package+'/',timeout=60)
    with (folder/'build.log').open('w') as log:
        try:docker('exec',container,'bash','-lc','cd /upauv_assignment && '+env+'colcon build --packages-select up_week2 up_week3',stdout=log,stderr=subprocess.STDOUT,timeout=300)
        except Exception:
            print((folder/'build.log').read_text());raise
    config={'domain':domain,'partition':partition,'run_id':run_id,'folder':str(folder),'maze':args.maze,'lighting':args.lighting}
    saved.write_text(json.dumps(config,indent=2))
    child=(env+f'export ROS_DOMAIN_ID={domain} IGN_PARTITION={shlex.quote(partition)} && '
           'echo $$ > /tmp/week3_visual_launch.pid && '+
           f'exec ros2 launch up_week3 week3.launch.py maze:={args.maze} lighting:={args.lighting} '
           f'x:=-5.0 y:=-5.0 yaw:=0.0 evaluate:=true rviz:=true run_id:={run_id}')
    print('ROS_DOMAIN_ID=',domain,'IGN_PARTITION=',partition,flush=True)
    print('Logs:',folder,flush=True)
    print('Previous-week nodes are shown below and saved to previous_weeks.log.',flush=True)
    print('Status in another HOST terminal: python3 '+str(Path(__file__).resolve())+' --status',flush=True)
    print('Ctrl+C stops THIS launch and its RViz/Gazebo children.',flush=True)
    with (folder/'launch.log').open('w') as log:
        proc=subprocess.Popen(['docker','exec','-e','ROS_DOMAIN_ID='+str(domain),'-e','IGN_PARTITION='+partition,
                               '-e','DISPLAY='+os.environ['DISPLAY'],container,'bash','-lc',child],
                              stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            # Follow this launch's file directly; no second ROS discovery session.
            with (folder/'launch.log').open() as live, (folder/'previous_weeks.log').open('w') as previous:
                last_state = None
                next_progress = 0.
                while proc.poll() is None:
                    for line in live:
                        if any('['+node in line for node in ('heartbeat_publisher','heartbeat_subscriber','camera_monitor','red_target_detector')):
                            previous.write(line);previous.flush()
                            print(line.rstrip(),flush=True)
                        elif '[WARN]' in line or '[ERROR]' in line or '[FATAL]' in line:
                            print(line.rstrip(),flush=True)
                        if '[maze_explorer]' not in line or ']: ' not in line:
                            continue
                        message = line.split(']: ', 1)[1].strip()
                        state = message.split(' | ', 1)[0]
                        if state != last_state or (' | ' in message and time.monotonic() >= next_progress):
                            print('Explorer:', message, flush=True)
                            if ' | ' in message:
                                next_progress = time.monotonic()+5
                        if state == 'COMPLETE' and last_state != 'COMPLETE':
                            print('MISSION COMPLETE: True', flush=True)
                        last_state = state
                    time.sleep(.25)
            code=proc.returncode
            print('Launch exited with code',code,'; logs:',folder/'launch.log',flush=True)
            print('The visual session is no longer running.',flush=True)
        except KeyboardInterrupt:
            subprocess.run(['docker','exec',container,'bash','-lc',
                            'kill -INT "$(cat /tmp/week3_visual_launch.pid)"'],timeout=10)
            try:proc.wait(timeout=30)
            except subprocess.TimeoutExpired:print('Launch did not exit within 30 seconds; next start will restart the container.',flush=True)
        finally:
            subprocess.run(['docker','cp',container+':/tmp/week3_results/'+run_id,str(folder/'evaluation')],
                           stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=20)

if __name__=='__main__':main()
