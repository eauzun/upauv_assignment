#!/usr/bin/env python3
"""Recheck a saved version-1 evaluation without overwriting the original result."""
import argparse
import hashlib
import json
from pathlib import Path
from metrics import read_world,target_errors,target_visible,continuous_hold


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run_dir',type=Path);parser.add_argument('world',type=Path);parser.add_argument('--z',type=float,default=-1.)
    args=parser.parse_args();folder=args.run_dir;result=json.loads((folder/'result.json').read_text())
    boxes,target=read_world(args.world);truth=json.loads((folder/'truth_poses.json').read_text())
    samples=[]
    for t,x,y,yaw in truth:
        distance,offset=target_errors((x,y,yaw),target)
        valid=offset is not None and abs(offset)<=.1 and .75<=distance<=1.25 and target_visible((x,y,yaw),target,boxes,args.z)
        samples.append((t,valid))
    hold=continuous_hold(samples,result['end_time_sim_s'])
    success=result['reported_complete'] and hold>=5 and result['end_time_sim_s']<=600 and not result['failure']
    report={'original_result':str(folder/'result.json'),'original_success':result['success'],
            'original_hold_s':result['completion_verified_hold_s'],'geometric_hold_s':hold,'rechecked_success':success,
            'assumptions':'saved truth poses; fixed depth --z; same SDF geometry as the recorded run; original result preserved',
            'world_sha256':hashlib.sha256(args.world.read_bytes()).hexdigest()}
    (folder/'hold_reanalysis.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))

if __name__=='__main__':main()
