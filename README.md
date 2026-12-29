<div align="center">

# 지능로봇공학입문 Term Project(2026-1)

### Environment

Ubuntu 22.04, ROS 2 Humble, Python, IKPy, Dynamixel, Fusion 360

<img src="images/circle.gif" width="49%" alt=""> <img src="images/box.gif" width="49%" alt="">
<img src="images/arm.jpg" width="49%" alt=""> <img src="images/arm-pen.jpg" width="49%" alt="">

</div>

## Award

학과 경진대회 Robot Arm Challenge 대상

## Missions

1. **Circle Drawing**: 펜 그리퍼를 달고 종이 위에 원을 그립니다.
2. **Pick & Place**: 집게 그리퍼로 서랍을 열어 박스 3개를 넣고 닫은 뒤, 나머지 박스를 서랍 위에 3층으로 쌓습니다.

## Hardware

| Part | Motor | Qty |
|---|---|:---:|
| Base | XM430-W350 | 1 |
| Joint | AX-18A | 3 |
| Gripper | XC330-T288 | 1 |

## DH Parameters

<table>
<tr>
<th>Circle Drawing</th>
<th>Pick & Place</th>
</tr>
<tr>
<td align="center"><img src="images/frames-circle.png" width="210" alt=""></td>
<td align="center"><img src="images/frames-box.png" width="210" alt=""></td>
</tr>
<tr>
<td valign="top">

| | θ | d | a | α |
|:---:|:---:|:---:|:---:|:---:|
| 0-1 | θ1 | d1 | 0 | 90° |
| 1-2 | θ2 + 90° | 0 | A2 | 0 |
| 2-3 | θ3 | 0 | A3 | 0 |
| 3-4 | θ4 | 0 | A4 | 0 |
| 4-H | -90° | 0 | -A5 | -90° |

</td>
<td valign="top">

| | θ | d | a | α |
|:---:|:---:|:---:|:---:|:---:|
| 0-1 | θ1 - 90° | d1 | 0 | 90° |
| 1-2 | θ2 + 90° | 0 | A2 | 0 |
| 2-3 | θ3 | 0 | A3 | 0 |
| 3-H | θ4 | 0 | A4 | 0 |

</td>
</tr>
<tr>
<td>d1 = 127.0, A2 = A3 = 134.5, A4 = 34, A5 = 38 (mm)</td>
<td>d1 = 125.626, A2 = A3 = 134.5, A4 = 102 (mm)</td>
</tr>
</table>
