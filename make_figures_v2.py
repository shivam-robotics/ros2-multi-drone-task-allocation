#!/usr/bin/env python3
"""Figures + tables for swarm_research (final dataset: task_priority column, v2 budgets).

Usage:  python3 make_figures_v2.py [log_dir] [out_dir]
Reads events_<condition>_*.csv (sim_time,event_type,drone_id,task_priority,detail).
Writes figures (pdf+png), results_table.csv, results_table.tex and prints a summary.
"""
import csv, glob, os, random, statistics as st, sys
from collections import Counter

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

LOG = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/ros2_work/src/swarm_research/data/log')
OUT = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else '~/ros2_work/src/swarm_research/data/result/plots_v2')
os.makedirs(OUT, exist_ok=True)

ORDER = ['baseline', 'moderate', 'severe', 'single_drone',
         'low_battery', 'drone_death_startup', 'drone_death_midtask']
LABEL = {'baseline': 'Baseline', 'moderate': 'Moderate link', 'severe': 'Severe link',
         'single_drone': 'Single drone', 'low_battery': 'Low battery (d1)',
         'drone_death_startup': 'Death at startup', 'drone_death_midtask': 'Death mid-task'}
COLOR = {'baseline': '#0072B2', 'moderate': '#56B4E9', 'severe': '#009E73',
         'single_drone': '#E69F00', 'low_battery': '#CC79A7',
         'drone_death_startup': '#D55E00', 'drone_death_midtask': '#D55E00'}
TASKCOL = {'1': '#0072B2', '2': '#E69F00', '3': '#009E73'}

plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.linewidth': 0.6, 'pdf.fonttype': 42})


def load_run(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                t = float(r['sim_time'])
            except (ValueError, KeyError, TypeError):
                continue
            rows.append((t, r['event_type'].strip(), r['drone_id'].strip(),
                         (r.get('task_priority') or '').strip(), (r.get('detail') or '').strip()))
    rows.sort(key=lambda x: x[0])
    return rows


def run_metrics(rows):
    assigns = [r for r in rows if r[1] == 'ASSIGN_SENT']
    done = [r for r in rows if r[1] == 'COMPLETED']
    perm = [r for r in rows if r[1] == 'PERMANENTLY_FAILED']
    if not assigns or not done:
        return None
    t0 = min(r[0] for r in assigns)
    t1 = max(r[0] for r in done + perm)
    m = {'makespan': t1 - t0,
         'completed': len({r[3] for r in done}),
         'assigns': len(assigns),
         'perm': len(perm),
         'per_drone': Counter(r[2] for r in assigns)}
    deaths = [r for r in rows if r[1] == 'FAILED' and r[4] == 'DRONE_DEAD']
    if deaths:
        td, p = deaths[0][0], deaths[0][3]
        m['death_t'] = td - t0
        nxt = [r[0] for r in assigns if r[3] == p and r[0] > td]
        fin = [r[0] for r in done if r[3] == p and r[0] > td]
        if nxt:
            m['reassign_latency'] = nxt[0] - td
        if fin:
            m['recovery_time'] = fin[0] - td
    return m


def mean_sd(v):
    return (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0) if v else (float('nan'), float('nan'))


M, FILES = {}, {}
for c in ORDER:
    paths = sorted(glob.glob(os.path.join(LOG, f'events_{c}_*.csv')))
    runs = []
    for p in paths:
        m = run_metrics(load_run(p))
        if m:
            runs.append(m)
            FILES.setdefault(c, []).append((m['makespan'], p))
    M[c] = runs
conds = [c for c in ORDER if M[c]]
if not conds:
    sys.exit(f'No events files found in {LOG}')

rows_out = []
print(f"{'condition':22s} runs  done/total  makespan mean+-sd [min,max]  assigns/run  assigns per drone")
for c in conds:
    ms = [m['makespan'] for m in M[c]]
    mu, sd = mean_sd(ms)
    done = sum(m['completed'] for m in M[c])
    total = 3 * len(M[c])
    reas = sum(m['assigns'] for m in M[c]) - total
    pd = Counter()
    for m in M[c]:
        pd.update(m['per_drone'])
    print(f"{c:22s} {len(M[c]):4d}  {done:3d}/{total:<3d}   {mu:6.1f}+-{sd:4.1f} [{min(ms):.0f},{max(ms):.0f}]   "
          f"{sum(m['assigns'] for m in M[c]) / len(M[c]):.2f}         {dict(pd)}")
    rows_out.append([LABEL[c], len(M[c]), f'{done}/{total}', f'{mu:.1f}', f'{sd:.1f}', reas])

with open(os.path.join(OUT, 'results_table.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['condition', 'runs', 'tasks_completed', 'makespan_mean_s', 'makespan_sd_s', 'extra_assignments'])
    w.writerows(rows_out)
with open(os.path.join(OUT, 'results_table.tex'), 'w') as f:
    f.write('\\begin{tabular}{lcccc}\n\\hline\n')
    f.write('Condition & Runs & Tasks done & Makespan (s) & Re-assign. \\\\\n\\hline\n')
    for r in rows_out:
        f.write(f'{r[0]} & {r[1]} & {r[2]} & ${r[3]}\\pm{r[4]}$ & {r[5]} \\\\\n')
    f.write('\\hline\n\\end{tabular}\n')


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name + '.pdf'))
    fig.savefig(os.path.join(OUT, name + '.png'), dpi=300)
    plt.close(fig)


rng = random.Random(0)


def boxes(ax, data, colors, positions, vert=True):
    bp = ax.boxplot(data, positions=positions, widths=0.55, showfliers=False, vert=vert,
                    patch_artist=True, medianprops=dict(color='black', lw=1.0),
                    whiskerprops=dict(lw=0.6), capprops=dict(lw=0.6), boxprops=dict(lw=0.6))
    for patch, col in zip(bp['boxes'], colors):
        patch.set_facecolor(col)
        patch.set_alpha(0.35)
    for pos, d, col in zip(positions, data, colors):
        j = [pos + rng.uniform(-0.17, 0.17) for _ in d]
        (ax.scatter(d, j, s=7, color=col, zorder=3, lw=0) if not vert
         else ax.scatter(j, d, s=7, color=col, zorder=3, lw=0))
        mu = st.mean(d)
        (ax.scatter([mu], [pos], marker='D', s=16, color='white', edgecolor='black', lw=0.7, zorder=4) if not vert
         else ax.scatter([pos], [mu], marker='D', s=16, color='white', edgecolor='black', lw=0.7, zorder=4))


fig, ax = plt.subplots(figsize=(3.5, 3.0))
data = [[m['makespan'] for m in M[c]] for c in conds]
pos = list(range(len(conds)))
boxes(ax, data, [COLOR[c] for c in conds], pos, vert=False)
ax.set_yticks(pos)
ax.set_yticklabels([f'{LABEL[c]} (n={len(M[c])})' for c in conds])
ax.invert_yaxis()
ax.set_xlabel('Makespan (s)')
ax.grid(axis='x', lw=0.3, alpha=0.5)
save(fig, 'fig_makespan_by_condition')

fc = [c for c in ('drone_death_midtask', 'drone_death_startup') if M.get(c)]
series, cols, labs = [], [], []
for c in fc:
    for key, nm, col in (('reassign_latency', 'reassignment', '#56B4E9'),
                         ('recovery_time', 'completion', '#D55E00')):
        v = [m[key] for m in M[c] if key in m]
        if v:
            series.append(v)
            cols.append(col)
            labs.append(f"{'Mid-task' if c.endswith('midtask') else 'Startup'}\n{nm}\n(n={len(v)})")
if series:
    fig, ax = plt.subplots(figsize=(3.5, 2.6))
    boxes(ax, series, cols, list(range(len(series))), vert=True)
    ax.set_xticks(range(len(series)))
    ax.set_xticklabels(labs, fontsize=6.5)
    ax.set_ylabel('Time since drone death (s)')
    ax.grid(axis='y', lw=0.3, alpha=0.5)
    save(fig, 'fig_recovery_time')
    print('\nrecovery (seconds since DRONE_DEAD):')
    for c in fc:
        for key in ('reassign_latency', 'recovery_time'):
            v = [m[key] for m in M[c] if key in m]
            if v:
                mu, sd = mean_sd(v)
                print(f'  {c:22s} {key:17s} n={len(v):2d} mean={mu:6.1f} sd={sd:5.1f} min={min(v):.1f} max={max(v):.1f}')

if M.get('baseline') and M.get('single_drone'):
    b = [m['makespan'] for m in M['baseline']]
    s = [m['makespan'] for m in M['single_drone']]
    (bm, bs), (sm, ss) = mean_sd(b), mean_sd(s)
    fig, ax = plt.subplots(figsize=(3.5, 2.4))
    ax.bar([0, 1], [sm, bm], yerr=[ss, bs], width=0.55, capsize=3,
           color=[COLOR['single_drone'], COLOR['baseline']], alpha=0.8, lw=0)
    ax.set_xticks([0, 1])
    ax.set_xticklabels([f'1 drone\n(n={len(s)})', f'2 drones\n(n={len(b)})'])
    ax.set_ylabel('Makespan (s)')
    ax.set_title(f'Speed-up {sm / bm:.2f}x', fontsize=8)
    ax.grid(axis='y', lw=0.3, alpha=0.5)
    save(fig, 'fig_scaling')
    print(f'\nscaling: single {sm:.1f}+-{ss:.1f}s, two-drone {bm:.1f}+-{bs:.1f}s, speed-up {sm / bm:.2f}x')

if FILES.get('drone_death_midtask'):
    fl = sorted(FILES['drone_death_midtask'])
    path = fl[len(fl) // 2][1]
    rows = load_run(path)
    t0 = min(r[0] for r in rows if r[1] == 'ASSIGN_SENT')
    open_ = {}
    segs = []
    for t, ev, d, p, det in rows:
        if ev == 'ASSIGN_SENT':
            open_[d] = (t, p)
        elif ev in ('COMPLETED', 'FAILED', 'PERMANENTLY_FAILED', 'PREEMPTED') and d in open_:
            s0, p0 = open_.pop(d)
            segs.append((d, p0, s0 - t0, t - t0, ev, det))
    drones = sorted({s[0] for s in segs})
    fig, ax = plt.subplots(figsize=(3.5, 1.9))
    for d, p, a, z, ev, det in segs:
        y = drones.index(d)
        dead = (ev == 'FAILED' and det == 'DRONE_DEAD')
        ax.barh(y, z - a, left=a, height=0.5, color=TASKCOL.get(p, '#999999'), alpha=0.85,
                hatch='///' if dead else None, edgecolor='black', lw=0.5)
        if z - a > 12:
            ax.text(a + (z - a) / 2, y, f'T{p}', ha='center', va='center', fontsize=6.5, color='white')
        if dead:
            ax.scatter([z], [y], marker='X', s=40, color='black', zorder=5)
    ax.set_yticks(range(len(drones)))
    ax.set_yticklabels(drones)
    ax.set_xlabel('Time since first assignment (s)')
    ax.grid(axis='x', lw=0.3, alpha=0.5)
    ax.text(0.99, 1.04, 'X = drone death', transform=ax.transAxes, ha='right', fontsize=6.5)
    save(fig, 'fig_timeline_midtask')
    print(f'\ntimeline run: {os.path.basename(path)}')

print(f'\nfigures + tables written to {OUT}')