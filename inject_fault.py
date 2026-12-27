#!/usr/bin/env python3
import argparse, csv, glob, os, subprocess, time

parser = argparse.ArgumentParser()
parser.add_argument('--drone', required=True, choices=['drone1', 'drone2'])
parser.add_argument('--mode', required=True, choices=['midtask', 'startup'])
parser.add_argument('--condition', required=True)
parser.add_argument('--start-time', type=float, required=True)
parser.add_argument('--after-acceptance', type=float, default=5.0)
parser.add_argument('--startup-delay', type=float, default=2.0)
parser.add_argument('--timeout', type=float, default=60.0)
args = parser.parse_args()

if args.mode == 'startup':
    time.sleep(args.startup_delay)
    subprocess.run(['ros2', 'topic', 'pub', '--once', f'/{args.drone}/inject_death', 'std_msgs/msg/Empty', '{}'])
    print(f"{args.drone} killed at startup, t={args.startup_delay}s")
    exit(0)

log_dir = 'src/swarm_research/data/log'
pattern = os.path.join(log_dir, f'events_{args.condition}_*.csv')

def find_events_file():
    deadline = time.time() + 15
    while time.time() < deadline:
        candidates = [f for f in glob.glob(pattern) if os.path.getmtime(f) >= args.start_time]
        if candidates:
            return max(candidates, key=os.path.getmtime)
        time.sleep(1)
    return None

events_path = find_events_file()
if not events_path:
    print("Could not find events file, skipping fault injection for this run.")
    exit(1)

deadline = time.time() + args.timeout
seen_accept = False
while time.time() < deadline:
    with open(events_path) as f:
        for row in csv.DictReader(f):
            if row['event_type'] == 'ACCEPTED' and row['drone_id'] == args.drone:
                seen_accept = True
                break
    if seen_accept:
        break
    time.sleep(1)

if not seen_accept:
    print(f"{args.drone} never accepted a task within {args.timeout}s — skipping kill.")
    exit(0)

time.sleep(args.after_acceptance)
subprocess.run(['ros2', 'topic', 'pub', '--once', f'/{args.drone}/inject_death', 'std_msgs/msg/Empty', '{}'])
print(f"{args.drone} killed {args.after_acceptance}s after accepting a task — guaranteed mid-flight.")