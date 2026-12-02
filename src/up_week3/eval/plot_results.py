#!/usr/bin/env python3
"""Plot and aggregate completed evaluate_run.py outputs; never invent missing runs."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/week3_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from metrics import world_pose


def main():
    parser=argparse.ArgumentParser();parser.add_argument('results',type=Path);args=parser.parse_args()
    reports=[]
    for file in sorted(args.results.glob('*/result.json')):
        r=json.loads(file.read_text());folder=file.parent;reports.append(r)
        fig,axes=plt.subplots(1,2,figsize=(11,4.5))
        for source,color in [('truth','#111827'),('raw','#f59e0b'),('filtered','#2563eb')]:
            values=json.loads((folder/(source+'_poses.json')).read_text())
            values=[p for p in values if p[0]<=r['end_time_sim_s']]
            points=[p[1:] if source=='truth' else world_pose(p[1:],r['origin']) for p in values]
            if points:axes[0].plot([p[0] for p in points],[p[1] for p in points],color=color,label=source)
        errors=list(csv.DictReader((folder/'errors.csv').open()))
        for source,color in [('raw','#f59e0b'),('filtered','#2563eb')]:
            points=[p for p in errors if p['source']==source]
            axes[1].plot([float(p['sim_time']) for p in points],[float(p['position_error_m']) for p in points],label=source,color=color)
        axes[0].set(xlabel='World x [m]',ylabel='World y [m]',title='Trajectories');axes[0].axis('equal')
        axes[1].set(xlabel='Simulation time [s]',ylabel='Position error [m]',title='Estimation error')
        for window in r.get('dropout_windows',[]):axes[1].axvspan(window['start'],window['end'],color='red',alpha=.12)
        for ax in axes:ax.grid(alpha=.2);ax.legend()
        fig.suptitle(r['run_id']);fig.tight_layout();fig.savefig(folder/'comparison.png',dpi=160);plt.close(fig)
    if not reports:raise SystemExit('No result.json files. Run evaluations first.')
    columns=['run_id','maze','lighting','success','complete_time_sim_s','collision_count','path_length_m',
             'filtered_rmse_m','raw_rmse_m','filtered_final_position_m','filtered_final_yaw_rad',
             'raw_final_position_m','raw_final_yaw_rad','final_target_distance_m','final_projected_center_error']
    with (args.results/'summary.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=columns);writer.writeheader()
        for r in reports:
            row={k:r.get(k) for k in columns}
            for source in ('filtered','raw'):
                row[source+'_rmse_m']=r[source]['position_rmse_m']
                row[source+'_final_position_m']=r[source]['final_position_error_m']
                row[source+'_final_yaw_rad']=r[source]['final_yaw_error_rad']
            writer.writerow(row)
    baseline=[r for r in reports if r['run_id']!='dropout']
    aggregate={'runs':len(baseline),'success_rate':sum(r['success'] for r in baseline)/len(baseline) if baseline else None,
               'total_collisions':sum(r['collision_count'] for r in baseline),
               'note':'Missing runs are not treated as successful; dropout runs should be analyzed separately.',
               'by_maze_lighting':{}}
    for maze in ('a','b'):
        for lighting in ('normal','dim'):
            group=[r for r in baseline if r['maze']==maze and r['lighting']==lighting]
            aggregate['by_maze_lighting'][maze+'_'+lighting]={'runs':len(group),'success_rate':sum(r['success'] for r in group)/len(group) if group else None}
    (args.results/'aggregate.json').write_text(json.dumps(aggregate,indent=2))
    print(json.dumps(aggregate,indent=2))

if __name__=='__main__':main()
