import numpy as np
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink

# ─── DH 파라미터 ──────────────────────────────────────────
D1 = 125.626
A2 = 114.5
A3 = 124.5
A4 = 0.0

# ─── ikpy 체인 정의 ───────────────────────────────────────
# θ,    d,      a,    α
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,          d=D1, a=0,   alpha=np.pi/2),  # Joint 1 XM430
    DHLink(theta=0+np.pi/2,  d=0,  a=A2,  alpha=0),         # Joint 2 AX18 숄더
    DHLink(theta=0,          d=0,  a=A3,  alpha=0),         # Joint 3 AX18 엘보
    DHLink(theta=0,          d=0,  a=A4,  alpha=0),         # Joint 4 AX18 리스트
])

# ─── 수동 DH 행렬 ─────────────────────────────────────────
def dh_matrix(theta_deg, d, a, alpha_deg):
    t     = np.radians(theta_deg)
    alpha = np.radians(alpha_deg)
    ct, st = np.cos(t), np.sin(t)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [ 0,     sa,     ca,    d],
        [ 0,      0,      0,    1]
    ])

def manual_fk(t1, t2, t3, t4):
    T1 = dh_matrix(t1, D1,  0, 90)
    T2 = dh_matrix(t2,  0, A2,  0)
    T3 = dh_matrix(t3,  0, A3,  0)
    T4 = dh_matrix(t4,  0, A4,  0)
    T  = T1 @ T2 @ T3 @ T4
    return T[0,3], T[1,3], T[2,3]

# ─── 검증 ─────────────────────────────────────────────────
test_cases = [
    (0,   0,   0,   0),
    (30,  45,  -30, 0),
    (0,   90,  -90, 0),
    (-45, 30,  60,  0),
]

print("=== DH 검증 (수동 FK vs ikpy FK) ===\n")
for t1, t2, t3, t4 in test_cases:
    # 수동 FK
    mx, my, mz = manual_fk(t1, t2, t3, t4)

    # ikpy FK (OriginLink 포함이라 angles 앞뒤로 0 추가)
    angles = [0, np.radians(t1), np.radians(t2), np.radians(t3), np.radians(t4)]
    T_ikpy = chain.forward_kinematics(angles)
    ix, iy, iz = T_ikpy[0,3], T_ikpy[1,3], T_ikpy[2,3]

    print(f"입력각도: θ1={t1:5.1f} θ2={t2:5.1f} θ3={t3:5.1f} θ4={t4:5.1f}")
    print(f"  수동FK : x={mx:8.3f}  y={my:8.3f}  z={mz:8.3f}")
    print(f"  ikpy FK: x={ix:8.3f}  y={iy:8.3f}  z={iz:8.3f}")
    diff = np.sqrt((mx-ix)**2 + (my-iy)**2 + (mz-iz)**2)
    print(f"  오차   : {diff:.6f} mm {'ok' if diff < 0.01 else 'DH 불일치'}")
    print()
