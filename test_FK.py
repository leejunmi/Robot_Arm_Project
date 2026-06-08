import numpy as np
import time
from dynamixel_sdk.controllerAX import *
from dynamixel_sdk.controllerXC import *

# ─── 링크 파라미터 (실제 값으로 교체 필요) ────────────────
D1 = 125.626   # mm: 베이스 높이 (바닥-> AX1까지)
A2 = 114.5    # mm: 상완 길이
A3 = 124.5    # mm: 전완 길이
A4 = 124.5    # mm: 리스트 → 펜 끝


# ─── 인코더 → 각도 변환 ───────────────────────────────────
def xm430_to_deg(enc):
    """XM430: 0~4095 → -180°~+180°"""
    return (enc / 4095.0) * 360.0 - 180.0

def ax18_to_deg(enc):
    """AX18: 0~1023 → -150°~+150° (512 = 0°)"""
    return (enc / 1023.0) * 300.0 - 150.0


# ─── DH 변환 행렬 ─────────────────────────────────────────
def dh_matrix(theta_deg, d, a, alpha_deg):
    """
    단일 DH 변환 행렬 T = Rot_z(θ) · Trans_z(d) · Trans_x(a) · Rot_x(α)
    """
    t = np.radians(theta_deg)
    alpha = np.radians(alpha_deg)

    ct, st = np.cos(t), np.sin(t)
    ca, sa = np.cos(alpha), np.sin(alpha)

    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [ 0,     sa,     ca,    d],
        [ 0,      0,      0,    1]
    ])


# ─── FK 계산 ─────────────────────────────────────────────
def forward_kinematics(theta1, theta2, theta3, theta4):
    """
    theta1~4: 각 조인트 각도 (도)
    반환: (x, y, z) 펜 끝 위치 (mm)
    """
    T1 = dh_matrix(theta1,  D1,  0, 90)   # Joint 1: XM430 베이스
    T2 = dh_matrix(theta2+90,   0, A2,  0)   # Joint 2: AX18 숄더
    T3 = dh_matrix(theta3,   0, A3,  0)   # Joint 3: AX18 엘보
    # T4 = dh_matrix(theta4,   0, A4,  0)   # Joint 4: AX18 리스트

    T = T1 @ T2 @ T3 #@ T4

    x = T[0, 3]
    y = T[1, 3]
    z = T[2, 3]
    return x, y, z


# ─── 원 생성 (IK 완성 후 사용할 목표 경로) ───────────────
def generate_circle(cx, cy, z_height, radius, num_points=36):
    """
    XY 평면 기준 원 경로 생성
    cx, cy: 원의 중심
    z_height: 펜이 닿는 z 높이
    radius: 원 반지름 (mm)
    """
    points = []
    for i in range(num_points + 1):
        angle = 2 * np.pi * i / num_points
        x = cx + radius * np.cos(angle)
        y = cy + radius * np.sin(angle)
        points.append((x, y, z_height))
    return points


# ─── FK 모니터링 메인 루프 ────────────────────────────────
if __name__ == "__main__":
    DEVICENAME = '/dev/ttyUSB0'
    BAUDRATE   = 115200

    portHandler = PortHandler(DEVICENAME)
    portHandler.openPort()
    portHandler.setBaudRate(BAUDRATE)

    # 컨트롤러 초기화
    XM1 = ControllerXC(portHandler, BAUDRATE, 10)  # XM430
    AX1 = ControllerAX(portHandler, BAUDRATE, 11)   # AX18 숄더
    AX2 = ControllerAX(portHandler, BAUDRATE, 12)   # AX18 엘보
    AX3 = ControllerAX(portHandler, BAUDRATE, 13)   # AX18 리스트
    XC1 = ControllerXC(portHandler, BAUDRATE, 14)   # AX18 리스트


    print("=== FK 모니터링 시작 (Ctrl+C로 종료) ===")
    print(f"링크 파라미터: D1={D1}mm, A2={A2}mm, A3={A3}mm, A4={A4}mm\n")

    if D1 == 0 and A2 == 0:
        print("경고: 링크 파라미터가 0입니다. 실제 값으로 교체하세요.\n")

    try:
        while True:
            # 인코더 읽기 (XM1 완성 후 주석 해제)
            xm1_enc = XM1.read_current_position()
            ax1_enc = AX1.read_current_position()
            ax2_enc = AX2.read_current_position()
            ax3_enc = AX3.read_current_position()

            # 각도 변환
            t1 = xm430_to_deg(xm1_enc)
            t2 = ax18_to_deg(ax1_enc)
            t3 = ax18_to_deg(ax2_enc)
            t4 = ax18_to_deg(ax3_enc)

            # FK
            x, y, z = forward_kinematics(t1, t2, t3, t4)

            print(f"[Encoder] XM={xm1_enc:4d}  AX1={ax1_enc:4d}  AX2={ax2_enc:4d}  AX3={ax3_enc:4d}")
            print(f"[Angle° ] θ1={t1:7.2f}  θ2={t2:7.2f}  θ3={t3:7.2f}  θ4={t4:7.2f}")
            print(f"[FK pos ] x={x:8.2f}mm  y={y:8.2f}mm  z={z:8.2f}mm")
            print("-" * 60)

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n종료")
    finally:
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()