import numpy as np
import time
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

# ─── DH 파라미터 ──────────────────────────────────────────
D1 = 132.0
A2 = 124.5
A3 = 134.5
A4 = 0.0

# ─── 펜 오프셋 ────────────────────────────────────────────
PEN_D =  25.0   # 로컬 z축 +25mm
PEN_A = -48.0   # 로컬 x축 -48mm

# ─── 박스 및 원 설정 (여기만 수정) ───────────────────────
BOX_DIST_FROM_BASE    = 100.0  # 원점 → 박스 가까운 밑변까지 (mm)
CIRCLE_RADIUS         =  30.0  # 원 반지름 (mm)
CIRCLE_OFFSET_FORWARD =  75.0  # 박스 밑변 중앙 기준 앞으로 (mm)
CIRCLE_OFFSET_SIDE    =   0.0  # 박스 밑변 중앙 기준 옆으로 (mm, +좌/-우)

CIRCLE_CENTER_X = -(BOX_DIST_FROM_BASE + CIRCLE_OFFSET_FORWARD)
CIRCLE_CENTER_Y = CIRCLE_OFFSET_SIDE
CIRCLE_CENTER_Z = 0.0

NUM_POINTS = 300

# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13
THRESHOLD  = 20

# ─── ikpy 체인 (3축만, Joint4 수식으로 계산) ─────────────
# chain = Chain(name='robot_arm', links=[
#     OriginLink(),
#     DHLink(theta=0,        d=D1,  a=0,     alpha=np.pi/2),
#     DHLink(theta=np.pi/2,  d=0,   a=A2,    alpha=0,
#            bounds=(-np.radians(150), np.radians(150))),
#     DHLink(theta=0,        d=0,   a=A3,    alpha=0,
#            bounds=(-np.radians(150), np.radians(150))),
#     DHLink(theta=0,        d=0,   a=A4,    alpha=0,
#            bounds=(-np.radians(150), np.radians(150))),  # Joint4
#     DHLink(theta=0,        d=PEN_D, a=PEN_A, alpha=0),  # 펜 고정 링크
# ], active_links_mask=[False, True, True, True, True, False])
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,        d=D1,  a=0,     alpha=np.pi/2),
    DHLink(theta=np.pi/2,  d=0,   a=A2,    alpha=0,
           bounds=(-np.radians(150), np.radians(150))),
    DHLink(theta=0,        d=0,   a=A3,    alpha=0,
           bounds=(-np.radians(150), np.radians(150))),
    DHLink(theta=0,        d=0,   a=PEN_D, alpha=0,
           bounds=(-np.radians(150), np.radians(150))),  # Joint4
    DHLink(theta=-np.pi, d=0, a=PEN_A, alpha=-np.pi/2),  # 펜 고정 링크
], active_links_mask=[False, True, True, True, True, False])

INIT_ANGLES = [0, 0, np.radians(75-90), np.radians(72), np.radians(-58), 0]
# = [0, 0, np.radians(-15), np.radians(72), np.radians(-58), 0]

# ─── 인코더 변환 ──────────────────────────────────────────
def deg_to_xm_enc(deg):
    return int((deg / 360.0) * 4095 + 2618)

# def deg_to_ax_enc(deg):
#     motor_deg = deg + 150.0
#     return int(motor_deg / 300.0 * 1023)
def deg_to_ax_enc(deg, is_joint2=False):
    if is_joint2:
        # Joint2는 theta 오프셋 90° 보정
        motor_deg = deg + 150.0 - 90.0
    else:
        motor_deg = deg + 150.0
    return int(motor_deg / 300.0 * 1023)


# ─── IK → 인코더 변환 ─────────────────────────────────────
def ik_to_encoders(target_xyz, prev_angles=None):
    x, y, z = target_xyz

    if prev_angles is None:
        init = [0, 0, np.radians(-45), 0]
    else:
        init = prev_angles

    angles = chain.inverse_kinematics(
        target_position=[x, y, z],
        initial_position=INIT_ANGLES
    )

    t1 = angles[1]
    t2 = angles[2]
    t3 = angles[3]

    # Joint4 수식으로 직접 계산 (펜 바닥 수직 유지)
    t4 = np.radians(90) - t2 - t3

    # 범위 체크
    # ax1_enc = deg_to_ax_enc(np.degrees(t2))
    # ax2_enc = deg_to_ax_enc(np.degrees(t3))
    # ax3_enc = deg_to_ax_enc(np.degrees(t4))
    xm1_enc = deg_to_xm_enc(np.degrees(t1))

    ax1_enc = deg_to_ax_enc(np.degrees(t2), is_joint2=True)
    ax2_enc = deg_to_ax_enc(np.degrees(t3))
    ax3_enc = deg_to_ax_enc(np.degrees(t4))

    if not (0 <= ax1_enc <= 1023):
        print(f"⚠️ AX1 범위 초과: {ax1_enc} (t2={np.degrees(t2):.1f}°)")
    if not (0 <= ax2_enc <= 1023):
        print(f"⚠️ AX2 범위 초과: {ax2_enc} (t3={np.degrees(t3):.1f}°)")
    if not (0 <= ax3_enc <= 1023):
        print(f"⚠️ AX3 범위 초과: {ax3_enc} (t4={np.degrees(t4):.1f}°)")

    return xm1_enc, ax1_enc, ax2_enc, ax3_enc, \
           (np.degrees(t1), np.degrees(t2), np.degrees(t3), np.degrees(t4)), \
           [t1, t2, t3, t4]


# ─── 원 경로 생성 ─────────────────────────────────────────
# def generate_circle():
#     points = []
#     for i in range(NUM_POINTS + 1):
#         angle = 2 * np.pi * i / NUM_POINTS
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         z = CIRCLE_CENTER_Z
#         points.append((x, y, z))
#     return points
def generate_circle():
    points = []
    for i in range(NUM_POINTS + 1):
        angle = 2 * np.pi * i / NUM_POINTS
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)  # x 변함
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)  # y 변함
        z = CIRCLE_CENTER_Z                                    # z 고정 (바닥)
        points.append((x, y, z))
    return points

# ─── 목표 위치로 이동 및 대기 ──────────────────────────────
def move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t):
    XM1.move(xm1_t)
    AX1.move(ax1_t)
    AX2.move(ax2_t)
    AX3.move(ax3_t)

    timeout = time.time() + 3.0
    while True:
        xm1_pos = XM1.read_current_position()
        ax1_pos = AX1.read_current_position()
        ax2_pos = AX2.read_current_position()
        ax3_pos = AX3.read_current_position()

        if (abs(xm1_pos - xm1_t) < THRESHOLD and
            abs(ax1_pos - ax1_t) < THRESHOLD and
            abs(ax2_pos - ax2_t) < THRESHOLD and
            abs(ax3_pos - ax3_t) < THRESHOLD):
            break

        if time.time() > timeout:
            print("⚠️ 타임아웃")
            break

        time.sleep(0.02)


# ─── 메인 ────────────────────────────────────────────────
if __name__ == "__main__":
    
    
    angles = [0, 0, np.radians(90), np.radians(0), np.radians(0), 0]
    T = chain.forward_kinematics(angles)
    print("펜 끝 위치:", np.round(T[:3, 3], 3))
    print("x축:", np.round(T[:3, 0], 3))
    print("y축:", np.round(T[:3, 1], 3))
    print("z축:", np.round(T[:3, 2], 3))

    print("=== 원 설정 ===")
    print(f"박스 시작:  원점에서 {BOX_DIST_FROM_BASE}mm")
    print(f"원 위치:    박스 밑변 중앙 기준 앞 {CIRCLE_OFFSET_FORWARD}mm / 옆 {CIRCLE_OFFSET_SIDE}mm")
    print(f"원 반지름:  {CIRCLE_RADIUS}mm")
    print(f"원 중심 좌표: ({CIRCLE_CENTER_X:.1f}, {CIRCLE_CENTER_Y:.1f}, {CIRCLE_CENTER_Z:.1f})\n")

    portHandler = PortHandler(DEVICENAME)
    portHandler.openPort()
    portHandler.setBaudRate(BAUDRATE)

    XM1 = ControllerXC(portHandler, BAUDRATE, XM1_ID)
    AX1 = ControllerAX(portHandler, BAUDRATE, AX1_ID)
    AX2 = ControllerAX(portHandler, BAUDRATE, AX2_ID)
    AX3 = ControllerAX(portHandler, BAUDRATE, AX3_ID)

    XM1.torque_enable()
    AX1.torque_enable()
    AX2.torque_enable()
    AX3.torque_enable()

    AX1.set_moving_speed(100)
    AX2.set_moving_speed(100)
    AX3.set_moving_speed(100)
    XM1.set_position_p_gain(800)

    # IK 사전 계산
    print("=== IeK 사전 계산 중 ===")
    circle_points = generate_circle()
    encoder_path  = []
    # prev_angles   = None
    # Wizard t2=240, t3=150, t4=150 → FK 기준
    prev_angles = None
    for i, (x, y, z) in enumerate(circle_points[:5]):
        xm1_e, ax1_e, ax2_e, ax3_e, angles, prev_angles = ik_to_encoders((x, y, z), prev_angles)
        print(f"[{i+1}] 각도: t1={angles[0]:.1f} t2={angles[1]:.1f} t3={angles[2]:.1f} t4={angles[3]:.1f}")
        print(f"[{i+1}] 인코더: xm1={xm1_e} ax1={ax1_e} ax2={ax2_e} ax3={ax3_e}")
        prev_angles = [0, np.radians(90), np.radians(0), 0]

    # for i, (x, y, z) in enumerate(circle_points):
    #     xm1_e, ax1_e, ax2_e, ax3_e, angles, prev_angles = ik_to_encoders((x, y, z), prev_angles)
    #     encoder_path.append((xm1_e, ax1_e, ax2_e, ax3_e))
    #     print(f"[{i+1:3d}/{NUM_POINTS+1}] xyz=({x:.1f},{y:.1f},{z:.1f}) "
    #           f"각도=({angles[0]:.1f},{angles[1]:.1f},{angles[2]:.1f},{angles[3]:.1f}) "
    #           f"enc=({xm1_e},{ax1_e},{ax2_e},{ax3_e})")

    input("\n준비되면 Enter 입력...")

    try:
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path):
            print(f"[{i+1:3d}/{NUM_POINTS+1}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

        print("원 그리기 완료")

    except KeyboardInterrupt:
        print("\n중단")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()