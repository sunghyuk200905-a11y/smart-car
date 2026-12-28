"""기록된 주행에서 출발 직후 화면 16장을 한 장으로: python3 tools/sheet.py [간격 s] → /tmp/s.png"""
import csv, cv2, glob, sys, numpy as np
D = sorted(glob.glob('runs/*_safe*'))[-1]
r = list(csv.DictReader(open(D + '/log.csv')))
i = next(k for k, x in enumerate(r) if x['lane_mode'] == 'drive')
t = float(r[i]['t']); g = float(sys.argv[1]) if len(sys.argv) > 1 else .25
f = glob.glob(D + '/*.y8')[0]
F = np.memmap(f, np.uint8, 'r'); F = F[:len(F) // 76800 * 76800].reshape(-1, 240, 320)
o = []
for k in range(16):
    x = min(r[i:], key=lambda q: abs(float(q['t']) - t - k * g))
    a = F[min(int(x['frame_seq']) - 1, len(F) - 1)].copy()
    a[:18] = 255
    cv2.putText(a, '%.2f ' % (k * g) + ' '.join(x[c][:5] for c in ('lane_mode', 'v_plan', 'steer_us', 'head_err', 'lookahead', 'kmax')), (2, 13), 0, .4, 0, 1)
    o.append(a)
cv2.imwrite('/tmp/s.png', np.vstack([np.hstack(o[j:j + 4]) for j in (0, 4, 8, 12)]))
