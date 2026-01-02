#!/usr/bin/env python3
import rclpy
import math
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import JointState

from dynamixel_sdk import (
    PortHandler, PacketHandler, GroupSyncWrite, COMM_SUCCESS
)

# ----- Control Table (Protocol 2.0, X series) -----
ADDR_TORQUE_ENABLE  = 64
ADDR_OPERATING_MODE = 11
ADDR_DRIVE_MODE     = 10
ADDR_GOAL_POSITION  = 116
LEN_GOAL_POSITION   = 4

OPERATING_MODE_POSITION = 4
DRIVE_MODE_MULTI_TURN   = 2
TORQUE_DISABLE          = 0
TORQUE_ENABLE           = 1

PROTOCOL_VERSION = 2.0
BAUDRATE = 1000000

class DynamixelServoTilt(Node):
    """
    Subscribe:
      /servo_tilt/desired_tilt_angle (std_msgs/Float64MultiArray)
        - data[0..5] : 각 서보의 goal position (틱, int형으로 캐스팅됨)

    Params (딱 2개):
      - ids (int[])              : 서보 ID 리스트 (기본 [11,12,13,14,15,16])
      - dev (string)             : 디바이스 경로 (기본 '/dev/ttyUSB0')
    """
    def __init__(self):
        super().__init__('dynamixel_servo_tilt')

        # ---- parameters: 최소화 ----
        self.declare_parameter('ids', [11, 12, 13, 14, 15, 16])
        self.declare_parameter('dev', '/dev/ttyUSB0')

        self.dxl_ids = list(self.get_parameter('ids').get_parameter_value().integer_array_value)
        self.dev = self.get_parameter('dev').get_parameter_value().string_value

        # ---- Dynamixel init ----
        self.port = PortHandler(self.dev)
        self.pkt = PacketHandler(PROTOCOL_VERSION)

        if not self.port.openPort():
            self.get_logger().fatal(f'Failed to open port: {self.dev}')
            raise RuntimeError('openPort failed')
        if not self.port.setBaudRate(BAUDRATE):
            self.get_logger().fatal(f'Failed to set baudrate: {BAUDRATE}')
            raise RuntimeError('setBaudRate failed')

        # 모든 모터를 Position 모드 + 멀티턴 + 토크 온
        for dxl_id in self.dxl_ids:
            self._w1(dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
            self._w1(dxl_id, ADDR_OPERATING_MODE, OPERATING_MODE_POSITION)
            self._w1(dxl_id, ADDR_DRIVE_MODE,     DRIVE_MODE_MULTI_TURN)
            self._w1(dxl_id, ADDR_TORQUE_ENABLE,  TORQUE_ENABLE)

        # SyncWrite 준비
        self.syncw = GroupSyncWrite(self.port, self.pkt, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

        # Subscriber: 틱 단위 값을 그대로 받는다
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.sub = self.create_subscription(
            JointState,
            '/actuator_servos',   # 퍼블리셔 토픽 이름과 동일하게
            self.cb_cmd,
            qos
        )

        self.get_logger().info(f'Init OK. IDs={self.dxl_ids}, dev={self.dev}, baud={BAUDRATE}')

    # ---- helpers ----
    def _w1(self, dxl_id: int, addr: int, val: int):
        _, result, error = self.pkt.write1ByteTxRx(self.port, dxl_id, addr, int(val))
        if result != COMM_SUCCESS or error != 0:
            self.get_logger().warn(f'ID{dxl_id} write1 addr{addr} val{val} -> res={result} err={error}')

    @staticmethod
    def _i32_to_le_bytes(val: int) -> bytes:
        # 음수 틱도 호환
        if val < 0:
            val = (1 << 32) + val
        return bytes([val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF, (val >> 24) & 0xFF])

    # ---- callback ----
    def cb_cmd(self, msg: JointState):
        # 1) position 필드로 받음
        positions = list(msg.position) if msg.position else []
        if not positions:
            return

        # 2) 안전 체크 및 길이 맞추기
        n = min(len(self.dxl_ids), len(positions))
        self.syncw.clearParam()

        for i in range(n):
            val = positions[i]
            # NaN/Inf 방지
            if not isinstance(val, (int, float)) or not math.isfinite(val):
                self.get_logger().warn(f'Index {i}: invalid value {val}, skip')
                continue

            ticks = int(round(val))  # 퍼블리셔가 틱을 실수로 보낸다는 가정
            ok = self.syncw.addParam(self.dxl_ids[i], self._i32_to_le_bytes(ticks))
            if not ok:
                self.get_logger().warn(f'addParam failed for ID {self.dxl_ids[i]}')

        res = self.syncw.txPacket()
        if res != COMM_SUCCESS:
            self.get_logger().warn(f'SyncWrite txPacket failed: result={res}')


def main(args=None):
    rclpy.init(args=args)
    node = DynamixelServoTilt()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
