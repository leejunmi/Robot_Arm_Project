import numpy as np
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink

D1 = 132.0
A2 = 124.5
A3 = 134.5
PEN_D = 25.0
PEN_A = 48.0

chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,        d=D1,  a=0,     alpha=np.pi/2),
    DHLink(theta=np.pi/2,  d=0,   a=A2,    alpha=0),
    DHLink(theta=0,        d=0,   a=A3,    alpha=0),
    DHLink(theta=0,        d=0,   a=PEN_D, alpha=0),
    DHLink(theta=-np.pi,   d=0,   a=PEN_A, alpha=-np.pi/2),
], active_links_mask=[False, True, True, True, True, False])

INIT_ANGLES = [0, 0, np.radians(90), np.radians(0), np.radians(0), 0]

# 원 중심 한 점만 테스트
angles = chain.inverse_kinematics(
    target_position=[-175, 0, 0],
    initial_position=INIT_ANGLES
)

t1 = np.degrees(angles[1])
t2 = np.degrees(angles[2])
t3 = np.degrees(angles[3])
t4 = np.degrees(angles[4])

print(f"t1={t1:.1f} t2={t2:.1f} t3={t3:.1f} t4={t4:.1f}")

# FK로 검증
T = chain.forward_kinematics(angles)
print("FK 펜 끝:", np.round(T[:3,3], 3))