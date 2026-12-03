# 一段实车录制的基线试跑检查：停靠时段（画面静止）、跟踪分段、亮度、回访误差
import argparse, csv, glob, pathlib, sys, numpy as np, cv2, car_report as C
n, run = sys.argv[1], pathlib.Path(sys.argv[2])
fs = sorted(glob.glob(n + '/rgb/*.png'))
t = np.array([float(pathlib.Path(f).stem) for f in fs]); t0 = float(open(n + '/rgb.txt').read().split('\n')[3].split()[0]); t -= t0
# 只看画面底部 30%（车前半米内的地面）：走动的人在 1.5 米外，不会进入这一块
small = [cv2.resize(cv2.imread(f, 0), (80, 60), interpolation=cv2.INTER_AREA)[42:].astype(np.float32) for f in fs]
diff = np.array([0.0] + [np.mean(np.abs(a - b)) for a, b in zip(small[1:], small[:-1])])
still = np.convolve(diff, np.ones(5) / 5, mode='same') < 1.8
stops, i = [], 0
while i < len(fs):
    j = i
    while j < len(fs) and still[j]: j += 1
    if j > i and t[j - 1] - t[i] >= 1.5: stops.append((round(float(t[i]), 1), round(float(t[j - 1]), 1)))
    i = j + 1
merged = []
for a0, b0 in stops:                      # 间隔不到 1 秒的静止段视为同一次停靠
    if merged and a0 - merged[-1][1] < 1.0: merged[-1] = (merged[-1][0], b0)
    else: merged.append((a0, b0))
stops = merged
print('length %.0fs, still periods:' % t[-1], stops)
r = C.one_run(run, 'base', t0, argparse.Namespace(split=None, p1=None, p2=None))
seg = []
for row in csv.DictReader(open(run / 'frames.csv')):
    x = float(row['timestamp']) - t0
    if row['state'] == '2':
        if not seg or seg[-1][1] < x - 0.2: seg.append([x, x])
        else: seg[-1][1] = x
print('tracked %.0f%%  init %.1fs  maps %d  segments: %s' % (r['ok_pct'], r['init_s'], r['maps'], ', '.join('%.1f-%.1fs' % tuple(s) for s in seg)))
g = [cv2.imread(f, 0) for f in fs[::20]]
print('brightness %.0f, FAST20 median %d' % (np.mean([x.mean() for x in g]), np.median([len(cv2.FastFeatureDetector_create(20).detect(x)) for x in g])))
mids = [s for s in stops if s[0] > r['init_s']]
if len(mids) >= 2:
    p1, p2 = mids[-2], mids[-1]
    tt, p = C.read_trajectory(run / 'FrameTrajectory.txt', t0)
    e, why = C.revisit_error(tt, p, p1, p2)
    print('stops used', p1, p2, 'revisit error', 'n/a: ' + why if why else '%.2f%% of path' % (100 * e))
else:
    print('fewer than two stops after initialisation')
