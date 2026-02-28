import numpy as np

# ============================================================
# UR5 ROBOT
# ============================================================
class UR5ROBOT():
    """
    Represents a UR5 robot with a Robotiq 85 gripper.
    """
    def __init__(self, initial_angles, pybullet_id):
        self.p = pybullet_id
        self.initial_angles = initial_angles
        self.eef_id = 7
        self.arm_num_dofs = 6

    def load_robot(self):
        """
        Loads the UR5 robot with a Robotiq 85 gripper.
        """
        self.robot_id = self.p.loadURDF(
            "Model/urdf/ur5_robotiq_85.urdf",
            [0,0,0.65],
            useFixedBase=True,
            flags=0
        )

        self.parse_joint_info()
        self.move_arm(self.initial_angles)

    def parse_joint_info(self):
        """
        Parses the joint information of the robot.
        """
        self.joints = []
        self.arm_joints = []

        for i in range(self.p.getNumJoints(self.robot_id)):
            info = self.p.getJointInfo(self.robot_id, i)
            joint_type = info[2]

            if joint_type == self.p.JOINT_REVOLUTE:
                self.arm_joints.append(i)
                self.joints.append(info)

        self.arm_joints = self.arm_joints[:6]

        self.arm_lower_limits = []
        self.arm_upper_limits = []

        for j in self.arm_joints:
            info = self.p.getJointInfo(self.robot_id, j)
            self.arm_lower_limits.append(info[8])
            self.arm_upper_limits.append(info[9])

    def move_arm(self, joint_angles):
        """
        Moves the robot arm to the specified joint angles.
        """
        for i, joint_id in enumerate(self.arm_joints):
            self.p.resetJointState(self.robot_id, joint_id, joint_angles[i])

    def get_ee_position(self):
        """
        Returns the end-effector position of the robot.
        """
        state = self.p.getLinkState(self.robot_id, self.eef_id)
        return np.array(state[0])
