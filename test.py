import pybullet as p
import pybullet_data
import time
import numpy as np
import math


class QuadrupedController:
    """简单四足机器人控制器（Laikago）"""

    def __init__(self, robot_id):
        self.robot_id = robot_id

        # 正确的 Laikago 关节映射
        self.leg_joints = {
            'FR': [0, 1, 2],
            'FL': [4, 5, 6],
            'RR': [8, 9, 10],
            'RL': [12, 13, 14]
        }

        # 步态参数
        self.stance_height = 0.35
        self.step_height = 0.05
        self.step_length = 0.01

        # 默认站立姿态
        self.stand_pose = [0.0, 0.67, -1.3]

    def print_joint_info(self):
        """打印关节信息"""
        print("\n========== Joint Info ==========")

        for i in range(p.getNumJoints(self.robot_id)):
            info = p.getJointInfo(self.robot_id, i)

            print(
                f"ID {i:<2} | "
                f"Name: {info[1].decode()}"
            )

        print("================================\n")

    def stand(self):
        """让机器人稳定站立"""

        for leg_name, joint_ids in self.leg_joints.items():

            for joint_id, angle in zip(joint_ids, self.stand_pose):

                p.setJointMotorControl2(
                    bodyUniqueId=self.robot_id,
                    jointIndex=joint_id,
                    controlMode=p.POSITION_CONTROL,
                    targetPosition=angle,
                    force=120
                )

    def trot_gait(self, t, leg_name, frequency=1.0):
        """
        简单 trot 步态
        """

        # 对角腿同相
        if leg_name in ['FR', 'RL']:
            phase = 0
        else:
            phase = np.pi

        cycle_phase = (
            2 * np.pi * frequency * t + phase
        ) % (2 * np.pi)

        # 摆动相
        if cycle_phase < np.pi:

            progress = cycle_phase / np.pi

            x = self.step_length * (progress - 0.5)

            z = self.step_height * np.sin(np.pi * progress)

        # 支撑相
        else:

            progress = (cycle_phase - np.pi) / np.pi

            x = self.step_length * (0.5 - progress)

            z = 0

        # ===== 简化 IK =====

        target_height = self.stance_height - z

        # hip 不左右摆动
        hip = 0

        # 简化腿部控制
        thigh = 0.67 + 0.8 * x

        if cycle_phase < np.pi:
           # 摆动相：收腿
          calf = -1.8 + 3.0 * z
        else:
           # 支撑相：伸直（关键）
           calf = -0.6

        return [hip, thigh, calf]

    def step(self, t, frequency=1.0):
        """执行步态"""

        for leg_name, joint_ids in self.leg_joints.items():

            target_angles = self.trot_gait(
                t,
                leg_name,
                frequency
            )

            for joint_id, angle in zip(
                    joint_ids,
                    target_angles
            ):

                p.setJointMotorControl2(
                    bodyUniqueId=self.robot_id,
                    jointIndex=joint_id,
                    controlMode=p.POSITION_CONTROL,
                    targetPosition=angle,
                    force=120
                )


def main():

    # ======================
    # 初始化 PyBullet
    # ======================

    p.connect(p.GUI)

    p.setAdditionalSearchPath(
        pybullet_data.getDataPath()
    )

    p.setGravity(0, 0, -9.8)

    p.setTimeStep(1. / 240.)

    # 地面
    p.loadURDF("plane.urdf")

    # ======================
    # 加载机器人
    # ======================

    startPos = [0, 0, 0.45]

    # 正常朝向
    startOrientation = p.getQuaternionFromEuler(
        [1, 0, 0]
    )

    robotId = p.loadURDF(
        "laikago/laikago_toes.urdf",
        startPos,
        startOrientation
    )

    # ======================
    # 创建控制器
    # ======================

    controller = QuadrupedController(robotId)

    controller.print_joint_info()

    dt = 1. / 240.

    # ======================
    # 先稳定站立
    # ======================

    print("机器人站立中...")

    for _ in range(480):  # 2 秒

        controller.stand()

        p.stepSimulation()

        time.sleep(dt)

    print("开始 trot 步态...")

    # ======================
    # 主循环
    # ======================

    t = 0

    try:

        while True:

            controller.step(
                t,
                frequency=1
            )

            p.stepSimulation()

            time.sleep(dt)

            t += dt

    except KeyboardInterrupt:

        print("仿真结束")

    p.disconnect()


if __name__ == '__main__':
    main()