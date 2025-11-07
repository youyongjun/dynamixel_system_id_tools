#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time
import numpy as np
from dynamixel_sdk import PortHandler, PacketHandler, GroupBulkWrite, GroupBulkRead

class DataCollectorNode(Node):
    def __init__(self):
        super().__init__('data_collector')

        # ===== Parameters =====
        self.DEVICENAME = '/dev/ttyUSB0'
        self.BAUDRATE = 57600
        self.PROTOCOL_VERSION = 2.0
        self.DT = 0.1
        self.N_STEP = 100

        self.DXL_IDS_ALL = [1, 2, 3, 4, 5, 6, 7]
        self.TYPE_A_IDS = [2, 4]
        self.TYPE_B_IDS = [i for i in self.DXL_IDS_ALL if i not in self.TYPE_A_IDS]

        self.MODE_A = 4
        self.MODE_B = 4

        self.VEL_SCALE_A = 0.229
        self.VEL_SCALE_B = 0.229
        self.CUR_SCALE_A = 2.69
        self.CUR_SCALE_B = 2.69

        self.UNIT2DEG = 360 / 4096
        self.DEG2UNIT = 4096 / 360

        self.lower_bound = np.array([-45, -90, -180, 0, -270, -180, -90]) * self.DEG2UNIT
        self.upper_bound = np.array([ 45, 105,  270, 120,  270,  -15,  90]) * self.DEG2UNIT

        self.PROF_VEL_A = 50
        self.PROF_ACC_A = 10
        self.PROF_VEL_B = 50
        self.PROF_ACC_B = 10

        # ===== Control table =====
        self.ADDR_TORQUE_ENABLE        = 64
        self.ADDR_OPERATING_MODE       = 11
        self.ADDR_PROFILE_ACCELERATION = 108
        self.ADDR_PROFILE_VELOCITY     = 112
        self.ADDR_GOAL_POSITION        = 116
        self.ADDR_PRESENT_CURRENT      = 126
        self.ADDR_PRESENT_VELOCITY     = 128
        self.ADDR_PRESENT_POSITION     = 132

        self.LEN_TORQUE_ENABLE   = 1
        self.LEN_OPERATING_MODE  = 1
        self.LEN_PROFILE_ACC     = 4
        self.LEN_PROFILE_VEL     = 4
        self.LEN_GOAL_POSITION   = 4
        self.LEN_PRESENT_CURRENT = 2
        self.LEN_PRESENT_VEL     = 4
        self.LEN_PRESENT_POS     = 4

        self.TORQUE_ENABLE  = 1
        self.TORQUE_DISABLE = 0

        # ===== SDK Setup =====
        self.portHandler = PortHandler(self.DEVICENAME)
        self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)

        if not self.portHandler.openPort():
            raise RuntimeError("Failed to open port")
        if not self.portHandler.setBaudRate(self.BAUDRATE):
            raise RuntimeError("Failed to set baudrate")

        self.groupWrite = GroupBulkWrite(self.portHandler, self.packetHandler)
        self.groupRead  = GroupBulkRead(self.portHandler, self.packetHandler)

        # ===== Initial setup =====
        # Torque OFF
        for dxl_id in self.DXL_IDS_ALL:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, self.TORQUE_DISABLE)

        # Operating mode / profiles
        for dxl_id in self.TYPE_A_IDS:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_OPERATING_MODE, self.MODE_A)
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCELERATION, self.PROF_ACC_A)
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY,     self.PROF_VEL_A)
        for dxl_id in self.TYPE_B_IDS:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_OPERATING_MODE, self.MODE_B)
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_ACCELERATION, self.PROF_ACC_B)
            self.packetHandler.write4ByteTxRx(self.portHandler, dxl_id, self.ADDR_PROFILE_VELOCITY,     self.PROF_VEL_B)

        # Torque ON
        for dxl_id in self.DXL_IDS_ALL:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, self.TORQUE_ENABLE)

        # Bulk Read Setup
        for dxl_id in self.DXL_IDS_ALL:
            self.groupRead.addParam(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POS)
            self.groupRead.addParam(dxl_id, self.ADDR_PRESENT_VELOCITY, self.LEN_PRESENT_VEL)
            self.groupRead.addParam(dxl_id, self.ADDR_PRESENT_CURRENT,  self.LEN_PRESENT_CURRENT)

        # ===== Trajectory =====
        traj_1 = np.arange(0.1, 30.1, 0.3)
        traj_2 = np.arange(0.1, 30.1, 0.3)
        traj_3 = np.zeros(100)
        traj_4 = np.zeros(100)
        traj_5 = np.zeros(100)
        traj_6 = -np.arange(0.1, 30.1, 0.3)
        traj_7 = np.zeros(100)
        self.traj = np.vstack([traj_1, traj_2, traj_3, traj_4, traj_5, traj_6, traj_7]) * self.DEG2UNIT
        self.N = self.traj.shape[1]

        # Move to initial position
        self.move_to_position(np.array([0, 0, 0, 0, 0, -15, 0]) * self.DEG2UNIT)

        # Logs
        nJ = len(self.DXL_IDS_ALL)
        self.pos_log  = np.full((nJ, self.N), np.nan)
        self.vel_log  = np.full((nJ, self.N), np.nan)
        self.cur_log  = np.full((nJ, self.N), np.nan)
        self.time_log = np.zeros(self.N)

        # Run
        self.collect_data()

        # Shutdown / park
        self.move_to_position(np.array([0, 1200, 0, 0, 0, -15, 0]))  # units
        self.torque_off()
        self.portHandler.closePort()

        # Save
        np.savetxt('pos_log.csv', np.vstack([self.time_log, self.pos_log]), delimiter=',')
        np.savetxt('vel_log.csv', np.vstack([self.time_log, self.vel_log]), delimiter=',')
        np.savetxt('cur_log.csv', np.vstack([self.time_log, self.cur_log]), delimiter=',')
        self.get_logger().info("Saved: pos_log.csv / vel_log.csv / cur_log.csv")

    # ===== Helpers =====
    def _to_bytes_le(self, val_int32):
        return int(val_int32).to_bytes(4, byteorder='little', signed=True)

    def _to_signed(self, val, bits):
        if val is None:
            return np.nan
        if val >= (1 << (bits - 1)):
            val -= (1 << bits)
        return val

    def move_to_position(self, positions):
        # positions: array of goal positions in **units**
        for i, dxl_id in enumerate(self.DXL_IDS_ALL):
            goal = int(positions[i])
            param_goal = self._to_bytes_le(goal)
            # >>> FIX: pass data_length <<<
            ok = self.groupWrite.addParam(dxl_id, self.ADDR_GOAL_POSITION, self.LEN_GOAL_POSITION, param_goal)
            if not ok:
                self.get_logger().warn(f"BulkWrite addParam failed (init) ID={dxl_id}")
        self.groupWrite.txPacket()
        self.groupWrite.clearParam()
        time.sleep(1)

    def torque_off(self):
        for dxl_id in self.DXL_IDS_ALL:
            self.packetHandler.write1ByteTxRx(self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, self.TORQUE_DISABLE)

    def collect_data(self):
        self.get_logger().info(f"Starting trajectory tracking (N={self.N}, dt={self.DT})")
        t0 = time.time()
        for k in range(self.N):
            # Write goals
            for j, dxl_id in enumerate(self.DXL_IDS_ALL):
                goal = int(np.clip(self.traj[j, k], self.lower_bound[j], self.upper_bound[j]))
                param_goal = self._to_bytes_le(goal)
                # >>> FIX: pass data_length <<<
                ok = self.groupWrite.addParam(dxl_id, self.ADDR_GOAL_POSITION, self.LEN_GOAL_POSITION, param_goal)
                if not ok:
                    self.get_logger().warn(f"BulkWrite addParam failed (step={k}) ID={dxl_id}")
            self.groupWrite.txPacket()
            self.groupWrite.clearParam()

            # Read
            self.groupRead.txRxPacket()
            for j, dxl_id in enumerate(self.DXL_IDS_ALL):
                if self.groupRead.isAvailable(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POS):
                    u = self.groupRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POS)
                    self.pos_log[j, k] = self._to_signed(u, 32)
                if self.groupRead.isAvailable(dxl_id, self.ADDR_PRESENT_VELOCITY, self.LEN_PRESENT_VEL):
                    u = self.groupRead.getData(dxl_id, self.ADDR_PRESENT_VELOCITY, self.LEN_PRESENT_VEL)
                    self.vel_log[j, k] = self._to_signed(u, 32)
                if self.groupRead.isAvailable(dxl_id, self.ADDR_PRESENT_CURRENT, self.LEN_PRESENT_CURRENT):
                    u = self.groupRead.getData(dxl_id, self.ADDR_PRESENT_CURRENT, self.LEN_PRESENT_CURRENT)
                    self.cur_log[j, k] = self._to_signed(u, 16)

            self.time_log[k] = time.time() - t0

            # Sleep to maintain DT
            next_t = (k + 1) * self.DT
            now = time.time() - t0
            if next_t > now:
                time.sleep(next_t - now)

def main(args=None):
    rclpy.init(args=args)
    node = DataCollectorNode()
    # 이 노드는 __init__에서 모든 작업을 끝내므로 spin 불필요
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
