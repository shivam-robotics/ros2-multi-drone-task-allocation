#!/usr/bin/env python3
import argparse, csv, glob, os, signal, subprocess, time

CONDITIONS = ['baseline', 'moderate', 'severe']

FAULT_CONDITIONS = {
    'drone_death_midtask': {'drone': 'drone1', 'mode': 'midtask'},
    'drone_death_startup': {'drone': 'drone1', 'mode': 'startup'},
}
LOW_BATTERY_CONDITIONS = {
    'low_battery': {'battery1': 15, 'battery2': 100},
}
SINGLE_DRONE_CONDITIONS = {'single_drone'}


def check_clean_start():
    result = subprocess.run(
        ['pgrep', '-f', 'install/swarm_research/lib/swarm_research/'],
        capture_output=True, text=True
    )
    if result.stdout.strip():
        print("WARNING: swarm_research processes already running before batch start:")
        print(result.stdout)
        print("Run: pkill -9 -f install/swarm_research/lib/swarm_research/")
        exit(1)


def find_run_events_file(condition, start_time, log_dir='src/swarm_research/data/log', timeout=15):
    """Wait for data_logger to create this run's events file, then return its path."""
    deadline = time.time() + timeout
    pattern = os.path.join(log_dir, f'events_{condition}_*.csv')
    while time.time() < deadline:
        candidates = [f for f in glob.glob(pattern) if os.path.getmtime(f) >= start_time]
        if candidates:
            return max(candidates, key=os.path.getmtime)
        time.sleep(1)
    return None


def count_terminal_tasks(events_path):
    terminal_ids = set()
    try:
        with open(events_path) as f:
            for row in csv.DictReader(f):
                if row['event_type'] in ('COMPLETED', 'PERMANENTLY_FAILED'):
                    terminal_ids.add(row['task_priority'])
    except (FileNotFoundError, PermissionError, KeyError):
        pass
    return len(terminal_ids)


def run_once(condition, run_index, duration, manifest_writer, total_tasks=3, poll_interval=5):
    print(f"[{condition} #{run_index}] launching...")
    start = time.time()

    launch_cmd = ['ros2', 'launch', 'swarm_research', 'swarm.launch.py', f'condition:={condition}']
    if condition in LOW_BATTERY_CONDITIONS:
        cfg = LOW_BATTERY_CONDITIONS[condition]
        launch_cmd += [f'battery1:={cfg["battery1"]}', f'battery2:={cfg["battery2"]}']
    if condition in SINGLE_DRONE_CONDITIONS:
        launch_cmd.append('single_drone:=true')

    proc = subprocess.Popen(
        launch_cmd,
        preexec_fn=os.setsid,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )

    fault_proc = None
    if condition in FAULT_CONDITIONS:
        cfg = FAULT_CONDITIONS[condition]
        cmd = ['python3', 'inject_fault.py', '--drone', cfg['drone'], '--mode', cfg['mode'],
            '--condition', condition, '--start-time', str(start)]
        fault_proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    events_path = find_run_events_file(condition, start)
    early = False
    deadline = start + duration

    while time.time() < deadline:
        if proc.poll() is not None:
            early = True
            break
        if events_path and count_terminal_tasks(events_path) >= total_tasks:
            print(f"[{condition} #{run_index}] all {total_tasks} tasks done — ending early "
                  f"at {time.time()-start:.0f}s instead of waiting {duration}s.")
            early = True
            break
        time.sleep(poll_interval)

    if proc.poll() is None:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)

    if fault_proc and fault_proc.poll() is None:
        fault_proc.terminate()

    subprocess.run(['pkill', '-9', '-f', 'install/swarm_research/lib/swarm_research/'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'inject_fault.py'], check=False)
    time.sleep(2)

    elapsed = time.time() - start
    manifest_writer.writerow([condition, run_index, start, elapsed, early])
    print(f"[{condition} #{run_index}] done in {elapsed:.1f}s (early_exit={early})")


def main():
    check_clean_start()

    parser = argparse.ArgumentParser()
    parser.add_argument('--runs', type=int, default=15)
    parser.add_argument('--duration', type=int, default=360)
    parser.add_argument('--conditions', nargs='+', default=CONDITIONS)
    args = parser.parse_args()

    os.makedirs('src/swarm_research/data/result', exist_ok=True)
    manifest_path = 'src/swarm_research/data/result/experiment_manifest.csv'
    with open(manifest_path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['condition', 'run_index', 'start_time', 'elapsed_s', 'early_exit'])
        for condition in args.conditions:
            for i in range(args.runs):
                run_once(condition, i, args.duration, writer)
                f.flush()

    print(f"All runs done. Manifest -> {manifest_path}")


if __name__ == '__main__':
    main()