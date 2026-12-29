import os
import numpy as np
import time
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

if os.name == 'nt':
    import msvcrt
    def getch():
        return msvcrt.getch().decode()
else:
    import sys, tty, termios
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    def getch():
        try:
            tty.setraw(sys.stdin.fileno())
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch


# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13

THRESHOLD  = 10

# ─── 링크 파라미터 (실제 값으로 교체) ────────────────────
D1 = 125.626   # mm: 베이스 높이 (바닥-> AX1까지)
A2 = 114.5    # mm: 상완 길이
A3 = 124.5    # mm: 전완 길이
A4 = 0    # mm: 리스트 → 펜 끝

# ─── 초기 위치 각도 (FK 기준) ─────────────────────────────
INIT_THETA1 =  0.0   # XM1 베이스  (도)
INIT_THETA2 =  0.0   # AX1 숄더   (도)  ← 0° = 수직 (모터 150°)
INIT_THETA3 =  0.0   # AX2 엘보   (도)  ← 0° = 수직 (모터 150°)
INIT_THETA4 =  0.0   # AX3 리스트 (도)  ← 0° = 수직 (모터 150°)


# ─── 인코더 ↔ 각도 변환 ──────────────────────────────────
def xm_enc_to_deg(enc):
    """XM430: 0~4095 → -180°~+180° (2048 = 0°)"""
    return (enc - 2618) / 4095.0 * 360.0
# 다시 꽂으면 여기 수정
# 230 / 360 * 4095 = 2618

def ax_enc_to_deg(enc):
    """AX18: 150°를 FK 원점(0°)으로 정의"""
    motor_deg = (enc / 1023.0) * 300.0
    return motor_deg - 150.0

def deg_to_xm_enc(deg):
    return int((deg / 360.0) * 4095 + 2618)
# 다시 꽂으면 여기 수정

def deg_to_ax_enc(fk_deg):
    motor_deg = fk_deg + 150.0
    return int(motor_deg / 300.0 * 1023)


# ─── DH 변환 행렬 ─────────────────────────────────────────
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


# ─── FK 계산 ──────────────────────────────────────────────
def forward_kinematics(t1, t2, t3, t4):
    T1 = dh_matrix(t1, D1,  0, 90)
    T2 = dh_matrix(t2,  0, A2,  0)
    T3 = dh_matrix(t3,  0, A3,  0)
    T4 = dh_matrix(t4,  0, A4,  0)
    T  = T1 @ T2 @ T3 @ T4
    return T[0, 3], T[1, 3], T[2, 3]


# ─── 초기 위치 이동 ───────────────────────────────────────
def move_to_init(XM1, AX1, AX2, AX3):
    xm1_target = deg_to_xm_enc(INIT_THETA1)
    ax1_target = deg_to_ax_enc(INIT_THETA2)
    ax2_target = deg_to_ax_enc(INIT_THETA3)
    ax3_target = deg_to_ax_enc(INIT_THETA4)

    print("=== 초기 위치로 이동 중 ===")
    print(f"목표 인코더값 → XM1:{xm1_target} AX1:{ax1_target} AX2:{ax2_target} AX3:{ax3_target}\n")

    XM1.torque_enable()
    AX1.torque_enable()
    AX2.torque_enable()
    AX3.torque_enable()

    # 속도 설정 (낮을수록 느림)
    AX1.set_moving_speed(50)   # AX18: 0~1023
    AX2.set_moving_speed(50)
    AX3.set_moving_speed(50)
    XM1.set_position_p_gain(50)  # XM430: 낮출수록 느리게 반응

    XM1.move(xm1_target)
    AX1.move(ax1_target)
    AX2.move(ax2_target)
    AX3.move(ax3_target)

    while True:
        xm1_pos = XM1.read_current_position()
        ax1_pos = AX1.read_current_position()
        ax2_pos = AX2.read_current_position()
        ax3_pos = AX3.read_current_position()

        if (abs(xm1_pos - xm1_target) < THRESHOLD and
            abs(ax1_pos - ax1_target) < THRESHOLD and
            abs(ax2_pos - ax2_target) < THRESHOLD and
            abs(ax3_pos - ax3_target) < THRESHOLD):
            break

        time.sleep(0.05)

    print("초기 위치 도달 완료\n")


# ─── 메인 ────────────────────────────────────────────────
if __name__ == "__main__":

    portHandler = PortHandler(DEVICENAME)

    if portHandler.openPort():
        print("포트 열기 성공")
    else:
        print("포트 열기 실패")
        getch()
        quit()

    if portHandler.setBaudRate(BAUDRATE):
        print("보드레이트 설정 성공\n")
    else:
        print("보드레이트 설정 실패")
        getch()
        quit()

    XM1 = ControllerXC(portHandler, BAUDRATE, XM1_ID)
    AX1 = ControllerAX(portHandler, BAUDRATE, AX1_ID)
    AX2 = ControllerAX(portHandler, BAUDRATE, AX2_ID)
    AX3 = ControllerAX(portHandler, BAUDRATE, AX3_ID)

    if D1 == 0 and A2 == 0:
        print("⚠️  경고: 링크 파라미터가 0입니다. 실제 값으로 교체하세요.\n")

    # 초기 위치로 이동
    move_to_init(XM1, AX1, AX2, AX3)

    # FK 모니터링 루프
    print("=== FK 모니터링 시작 (Ctrl+C로 종료) ===\n")
    try:
        while True:
            xm1_enc = XM1.read_current_position()
            ax1_enc = AX1.read_current_position()
            ax2_enc = AX2.read_current_position()
            ax3_enc = AX3.read_current_position()

            t1 = xm_enc_to_deg(xm1_enc)
            t2 = ax_enc_to_deg(ax1_enc)
            t3 = ax_enc_to_deg(ax2_enc)
            t4 = ax_enc_to_deg(ax3_enc)

            x, y, z = forward_kinematics(t1, t2, t3, t4)

            print(f"[Encoder] XM1={xm1_enc:4d}  AX1={ax1_enc:4d}  AX2={ax2_enc:4d}  AX3={ax3_enc:4d}")
            print(f"[Angle° ] θ1={t1:7.2f}  θ2={t2:7.2f}  θ3={t3:7.2f}  θ4={t4:7.2f}")
            print(f"[FK pos ] x={x:8.2f}mm  y={y:8.2f}mm  z={z:8.2f}mm")
            print("-" * 60)

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n종료")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()