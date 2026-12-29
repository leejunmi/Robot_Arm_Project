import numpy as np
import time
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

# ─── DH 파라미터 ──────────────────────────────────────────
D1 = 127.0 
A2 = 124.5
A3 = 134.5
A4 = 0.0

# ─── 펜 오프셋 ────────────────────────────────────────────
BOX_DIST_FROM_BASE    = 60 +75 # 원점 → 박스 가까운 밑변까지 거리 (mm)
CIRCLE_RADIUS         = 20 # 원 반지름 (mm)
CIRCLE_OFFSET_FORWARD =  100 # 박스 밑변 중앙 기준 앞으로 (mm)
CIRCLE_OFFSET_SIDE    = 20  # 박스 밑변 중앙 기준 옆으로 (mm, +우/-좌)

''' 먼 원 side-20 '''
# CIRCLE_OFFSET_SIDE = CIRCLE_OFFSET_SIDE-20
# PEN_LEN = 39.0 -20  # 펜 길이 48mm (앞방향) 
''' 가까운 원 side '''
# CIRCLE_OFFSET_SIDE = CIRCLE_OFFSET_SIDE-25
# PEN_LEN = 39.0 -10  # 펜 길이 48mm (앞방향) 
'''아무 것도 X'''
CIRCLE_OFFSET_SIDE = CIRCLE_OFFSET_SIDE
PEN_LEN = 38.0  # 펜 길이(앞방향) 
PEN_Z   = 34.0   # 혼 기준 위로 34


CIRCLE_CENTER_X = -(BOX_DIST_FROM_BASE + CIRCLE_OFFSET_FORWARD)
CIRCLE_CENTER_Y = CIRCLE_OFFSET_SIDE
CIRCLE_CENTER_Z = 52.0

# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13
THRESHOLD  = 10

# ─── ikpy 체인 ───────────────────────────────────────────
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,        d=D1,    a=0,      alpha=np.pi/2),
    DHLink(theta=np.pi/2,  d=0,     a=A2,     alpha=0,
           bounds=(np.radians(-150), np.radians(225-150))),
    DHLink(theta=0,        d=0,     a=A3,     alpha=0),
    DHLink(theta=0, d=0, a=PEN_Z, alpha=0,
       bounds=(np.radians(-150), np.radians(150))),  # Joint4
    DHLink(theta=-np.pi/2,        d=0, a=-PEN_LEN, alpha=-np.pi/2),
    



    # DHLink(theta=0,        d=0,     a=A4,     alpha=0),
    # DHLink(theta=0,        d=PEN_Z, a=PEN_LEN, alpha=0),
], active_links_mask=[False, True, True, True, True, False])

INIT_ANGLES = [0, 0, np.radians(75-90), np.radians(72), np.radians(-58), 0]

# ─── 인코더 변환 ──────────────────────────────────────────
def deg_to_xm_enc(deg):
    return int((deg / 360.0) * 4095 + 2048)

# def deg_to_ax_enc(deg):
#     motor_deg = deg + 150.0
#     return int(motor_deg / 300.0 * 1023)

def deg_to_ax_enc(deg):
    motor_deg = deg + 150.0
    return int(np.clip(motor_deg / 300.0 * 1023, 0, 1023))


# ─── IK → 인코더 변환 ─────────────────────────────────────
def ik_to_encoders(target_xyz):
    x, y, z = target_xyz

    # angles = chain.inverse_kinematics(
    #     target_position=[x, y, z],
    #     initial_position=INIT_ANGLES
    # )

    TARGET_ORIENTATION = np.array([
    [ 0,  0, -1],
    [ 0,  1,  0],
    [ 1,  0,  0]
])
    angles = chain.inverse_kinematics(
target_position=[x, y, z],
    target_orientation=TARGET_ORIENTATION,
    orientation_mode="all",
    initial_position=INIT_ANGLES)

    t1 = np.degrees(angles[1])
    t2 = np.degrees(angles[2])
    t3 = np.degrees(angles[3])
    # t4 = 90.0 - t2 - t3
    t4 = np.degrees(angles[4])

    xm1_enc = deg_to_xm_enc(t1)
    ax1_enc = deg_to_ax_enc(t2)
    ax2_enc = deg_to_ax_enc(t3)
    ax3_enc = deg_to_ax_enc(t4)

    print(f"목표: ({x:.1f}, {y:.1f}, {z:.1f})")
    print(f"각도: t1={t1:.1f} t2={t2:.1f} t3={t3:.1f} t4={t4:.1f}")
    print(f"인코더: xm1={xm1_enc} ax1={ax1_enc} ax2={ax2_enc} ax3={ax3_enc}")

    return xm1_enc, ax1_enc, ax2_enc, ax3_enc


# ─── 목표 위치로 이동 및 대기 ──────────────────────────────
def move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t):
    XM1.move(xm1_t)
    AX1.move(ax1_t)
    AX2.move(ax2_t)
    AX3.move(ax3_t)

    timeout = time.time() + 8.0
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
            print(f"⚠️ 타임아웃 - 현재:({xm1_pos},{ax1_pos},{ax2_pos},{ax3_pos}) 목표:({xm1_t},{ax1_t},{ax2_t},{ax3_t})")
            break

        time.sleep(0.02)


# ─── 메인 ────────────────────────────────────────────────
if __name__ == "__main__":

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

    AX1.set_moving_speed(20)
    AX2.set_moving_speed(20)
    AX3.set_moving_speed(20)
    XM1.set_position_p_gain(1200)

    # 원 중심으로 이동
    xm1_e, ax1_e, ax2_e, ax3_e = ik_to_encoders(
        (CIRCLE_CENTER_X, CIRCLE_CENTER_Y, CIRCLE_CENTER_Z)
    )
    # angles_fk = [0, np.radians(-10.6), np.radians(55.1), np.radians(88.5), np.radians(-53.6), 0]
    # T = chain.forward_kinematics(angles_fk)
    # print("FK 펜 끝 위치:", np.round(T[:3, 3], 3))

    # angles_fk = [0, np.radians(1.49), np.radians(67.09), 
    #             np.radians(89.36), np.radians(-62.9), 0]
    # T = chain.forward_kinematics(angles_fk)
    # print("실제 FK 위치:", np.round(T[:3, 3], 3))




    input("\n준비되면 Enter 입력...")

    try:
        print("원 중심으로 이동 중...")
        move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)
        print("도달 완료")

    except KeyboardInterrupt:
        print("\n중단")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()