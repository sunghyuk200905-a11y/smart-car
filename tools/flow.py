"""기록에서 바닥 무늬가 흐른 방향으로 '카메라가 차의 진행 방향에서 몇 도 틀어졌나'를 잰다.
python3 tools/flow.py 기록폴더 [pitch] [roll]"""
import csv, glob, math, sys, cv2, numpy as np
sys.path.insert(0, '.')
from racer.config import load_config
from racer.lane.birdseye import ground_to_image_h
D = sys.argv[1]; cam = dict(load_config(None, 'safe', [])['camera'])
cam.update(pitch_deg=float(sys.argv[2]), roll_deg=float(sys.argv[3]), yaw_deg=0., x_offset_cm=0.)
Hi = np.linalg.inv(ground_to_image_h(cam, (320, 240)))
r = list(csv.DictReader(open(D + '/log.csv')))
F = np.memmap(glob.glob(D + '/*.y8')[0], np.uint8, 'r'); F = F[:len(F) // 76800 * 76800].reshape(-1, 240, 320)
i = next(k for k, x in enumerate(r) if x['lane_mode'] == 'drive'); t0 = float(r[i]['t'])
T = {}
for x in r[i:]: T.setdefault(int(x['frame_seq']) - 1, x)
def ground(p):
    q = np.column_stack([p, np.ones(len(p))]) @ Hi.T
    return q[:, :2] / q[:, 2:3]
n0 = min(T); print(D[-20:], 'frames', len(F), 'from', n0)
for a in range(n0, min(n0 + 66, len(F) - 5), 5):
    A, B = F[a].copy(), F[a + 5].copy()
    p = cv2.goodFeaturesToTrack(A, 150, .02, 5, mask=np.vstack([np.zeros((70, 320), np.uint8), np.full((145, 320), 255, np.uint8), np.zeros((25, 320), np.uint8)]))
    if p is None: continue
    q, ok, _ = cv2.calcOpticalFlowPyrLK(A, B, p, None, winSize=(21, 21), maxLevel=3)
    ok = ok.ravel() > 0
    g, h = ground(p[ok, 0]), ground(q[ok, 0])
    m = (g[:, 1] > 5) & (g[:, 1] < 90) & (h[:, 1] > 2) & (h[:, 1] < 95)
    if m.sum() < 8: continue
    M, inl = cv2.estimateAffinePartial2D(h[m], g[m], ransacReprojThreshold=1.0)   # 뒤 화면 좌표 → 앞 화면 좌표 = 차의 이동
    if M is None: continue
    x = T.get(a, {})
    print('t%.2f move %.1f,%.1f cm dir %+.0f rot %+.1f scale %.2f n%d/%d cmd %s d%s' % ((a - n0) / 30, M[0, 2], M[1, 2], math.degrees(math.atan2(M[0, 2], M[1, 2])), -math.degrees(math.atan2(M[1, 0], M[0, 0])), math.hypot(M[0, 0], M[1, 0]), inl.sum(), m.sum(), x.get('v_plan', '')[:5], x.get('steer_us', '')))
