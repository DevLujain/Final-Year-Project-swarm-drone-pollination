#!/usr/bin/env python3
"""compare_seeds.py - table for the Wed 18 Nov meeting.

Usage: python3 compare_seeds.py <mission_outputs/stage17 folder> <seed>
Reads A_baseline.txt, B_layers.txt, C_layers_vfirst.txt from the folder and prints
them next to the seed 42 numbers (5 Hz monitor) already in the deck.
"""
import re, sys, os

folder = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/Desktop/FYP/mission_outputs/stage17')
seed = sys.argv[2] if len(sys.argv) > 2 else '43'
LIMIT = 0.65

# seed 42, monitor at 5 Hz (from the deck)
REF = {'A_baseline':      ('92/95', 1452, 0.16, 10),
       'B_layers':        ('93/95', 1631, 0.76, 8),
       'C_layers_vfirst': ('90/95', 1780, 0.70, 8)}

def grab(text, pat, cast=str):
    m = re.search(pat, text)
    return cast(m.group(1)) if m else None

def read(name):
    p = os.path.join(folder, name + '.txt')
    if not os.path.exists(p):
        return None
    t = open(p, errors='replace').read()
    poll = grab(t, r'pollinated:\s*(\d+(?:\s*/\s*\d+)?)')
    dur = grab(t, r'duration:\s*([\d.]+)', float)
    mn = grab(t, r'overall minimum separation:\s*([\d.]+)', float)
    ep = grab(t, r'violation episodes[^:]*:\s*(\d+)', int)
    dup = grab(t, r'event pairs closer than 0\.5 m:\s*(\d+)', int)
    return poll, dur, mn, ep, dup

print(f'seed 42 (monitor 5 Hz, from the deck)  vs  seed {seed} (monitor 25 Hz)')
print(f'{"run":<17}{"seed":>5}{"flowers":>9}{"time s":>8}{"closest m":>11}{"episodes":>10}{"dup pairs":>10}  verdict (limit {LIMIT} m)')
for name, (p, d, m, e) in REF.items():
    print(f'{name:<17}{"42":>5}{p:>9}{d:>8}{m:>11.2f}{e:>10}{"-":>10}  {"PASS" if m >= LIMIT else "FAIL"}')
print('-' * 80)
for name in list(REF) + ['D_gate', 'E_gate_yield', 'F_yield_v3', 'G_3layers', 'H_safety_filter']:
    r = read(name)
    if r is None:
        print(f'{name:<17}{seed:>5}  (no file {name}.txt in {folder})'); continue
    p, d, m, e, dup = r
    f = lambda v, fmt: ('?' if v is None else format(v, fmt))
    verdict = '?' if m is None else ('PASS' if m >= LIMIT else 'FAIL')
    print(f'{name:<17}{seed:>5}{(p or "?").replace(" ",""):>9}{f(d,".0f"):>8}{f(m,".2f"):>11}{f(e,"d"):>10}{f(dup,"d"):>10}  {verdict}')
print('\nIf a column shows ?, open the run file and read that line by hand.')
print('Duplicate check: dup pairs 0 = no flower visited twice.')
