#!/usr/bin/env python3
"""Compile the production navigation core and run sensor-only closed-loop tests.
World geometry is used ONLY by this simulator to produce range/vision observations.
No world geometry or target position is passed to Navigation.
"""
from pathlib import Path
import subprocess
import tempfile
import sys
import concurrent.futures
root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix='up_week3_navigation_') as temp:
    folder = Path(temp)
    exe = folder/'navigation_sim'
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I'+str(root/'includes'), str(root/'code/Navigation/Navigation.cpp'),
                    str(root/'tests/navigation_sim.cpp'), '-o', str(exe)], check=True)
    lateral = folder/'lateral_regression'
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I'+str(root/'includes'), str(root/'code/Navigation/Navigation.cpp'),
                    str(root/'tests/lateral_regression.cpp'), '-o', str(lateral)], check=True)
    subprocess.run([str(lateral)], check=True)
    tracker = folder/'target_regression'
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I'+str(root/'includes'), str(root/'code/Navigation/Navigation.cpp'),
                    str(root/'tests/target_regression.cpp'), '-o', str(tracker)], check=True)
    subprocess.run([str(tracker)], check=True)

    subprocess.run([sys.executable, str(root/'tests/export_boxes.py'), str(folder)], check=True)
    def run(item):
        maze, seed = item
        result = subprocess.run([str(exe), str(folder/f'maze_{maze}.boxes'), str(seed)],
                                capture_output=True, text=True, timeout=60)
        return maze, seed, result
    cases = [(maze, seed) for maze in ('a', 'b') for seed in range(1, 5)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(run, cases))
    for maze, seed, result in results:
        print(f'maze={maze} seed={seed}: {result.stdout.strip()}')
        if result.returncode:
            print(result.stderr)
    if any(r.returncode for _, _, r in results):
        raise SystemExit(1)
    print('8/8 geometric closed-loop runs passed. Not a Gazebo/EKF/vision benchmark.')
