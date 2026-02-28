import time
import numpy as np

# ============================================================
# RRT NODE
# ============================================================
class Node:
    """
    Represents a node in the RRT tree.
    """
    def __init__(self, q):
        self.q = np.array(q)
        self.parent = None

# ============================================================
# APF-RRT PLANNER
# ============================================================
class APFRRTPlanner:
    """
    Implements the APF-RRT planner.
    """
    def __init__(self, robot, obstacles, table_id, pybullet_id, use_apf=False):
        self.p = pybullet_id
        self.robot = robot
        self.obstacles = obstacles
        self.table_id = table_id
        self.lower = np.array(robot.arm_lower_limits)
        self.upper = np.array(robot.arm_upper_limits)
        self.use_apf = use_apf

    # -------------------------------------------------
    # Main Planning Function
    # -------------------------------------------------
    def plan(self, start_q, goal_q,
             max_iter=1200,
             step_size=0.05,
             goal_bias=0.05):
        """
        Plans a path from start to goal using APF-RRT.
        """
        start_time = time.time()

        tree = [Node(start_q)]
        success = False

        for i in range(max_iter):

            q_rand = self.sample(goal_q, goal_bias)
            nearest_node = self.nearest(tree, q_rand)

            q_new = self.steer(nearest_node.q, q_rand, goal_q, step_size)

            if q_new is None:
                continue

            if not self.collision(q_new):

                new_node = Node(q_new)
                new_node.parent = nearest_node
                tree.append(new_node)

                if np.linalg.norm(q_new - goal_q) < 0.2:
                    success = True
                    break

        planning_time = time.time() - start_time

        if success:
            path = self.extract_path(new_node)
            path_length = self.compute_path_length(path)
            node_count = len(tree)
        else:
            path = []
            path_length = 0
            node_count = len(tree)

        return success, planning_time, path_length, node_count, path

    def sample(self, goal_q, goal_bias):
        """
        Samples a random configuration.
        """
        if np.random.rand() < goal_bias:
            return goal_q

        q = np.random.uniform(self.lower, self.upper)

        # Restrict shoulder_lift_joint (joint 1)
        q[1] = np.random.uniform(-2.5, -0.3)

        # Restrict elbow_joint
        q[2] = np.random.uniform(0.2, 2.5)

        return q

    def nearest(self, tree, q_rand):
        """
        Finds the nearest node in the tree to a random configuration.
        """
        dists = [np.linalg.norm(n.q - q_rand) for n in tree]
        return tree[np.argmin(dists)]

    def attractive(self, q, goal_q):
        """
        Returns the attractive force towards the goal.
        """
        return 1.0 * (goal_q - q)

    def repulsive(self, q):
        """
        Returns the repulsive force away from obstacles.
        """
        rep = np.zeros(6)
        influence = 0.25
        k_rep = 0.05

        # Set robot state
        for i, joint_id in enumerate(self.robot.arm_joints):
            self.p.resetJointState(self.robot.robot_id, joint_id, q[i])

        self.p.performCollisionDetection()

        for obs in self.obstacles:
            pts = self.p.getClosestPoints(self.robot.robot_id, obs, influence)

            for pt in pts:
                d = pt[8]
                if d < influence and d > 0:

                    # Contact normal in world frame
                    normal = np.array(pt[7])

                    magnitude = k_rep * (1/d - 1/influence) / (d**2)

                    rep += magnitude * np.random.uniform(-1,1,6)  # stochastic escape

        return rep

    def steer(self, q_near, q_rand, goal_q, step_size):
        """
        Returns the steering direction for a new configuration.
        """
        rand_dir = q_rand - q_near
        att = 0.5 * (goal_q - q_near)

        direction = rand_dir + att

        if self.use_apf:
            rep = self.repulsive(q_near)

            if np.linalg.norm(rep) > 0:
                direction += 0.02 * rep

            # Escape local minima
            if np.linalg.norm(direction) < 1e-3:
                direction += np.random.uniform(-1,1,6)

        if np.linalg.norm(direction) == 0:
            return None

        direction /= np.linalg.norm(direction)
        q_new = q_near + step_size * direction

        return np.clip(q_new, self.lower, self.upper)

    def collision(self, q):
        """
        Checks for collisions with obstacles and environment.
        """
        for i, joint_id in enumerate(self.robot.arm_joints):
            self.p.resetJointState(self.robot.robot_id, joint_id, q[i])

        # Workspace constraint
        ee_pos = self.robot.get_ee_position()
        if ee_pos[2] < 0.68:
            return True

        # Table
        if self.p.getContactPoints(self.robot.robot_id, self.table_id):
            return True

        # Obstacles
        for obs in self.obstacles:
            if self.p.getContactPoints(self.robot.robot_id, obs):
                return True

        return False

    def extract_path(self, node):
        """
        Extracts the path from the RRT tree.
        """
        path = []
        while node is not None:
            path.append(node.q)
            node = node.parent
        return path[::-1]

    def compute_path_length(self, path):
        """
        Computes the length of a path.
        """
        total = 0
        for i in range(len(path)-1):
            total += np.linalg.norm(path[i+1] - path[i])
        return total

    def smooth_path(self, path, iterations=100):
        """
        Smooths a path using random sampling.
        """
        if len(path) < 3:
            return path

        path = list(path)

        for _ in range(iterations):

            if len(path) < 3:
                break

            i = np.random.randint(0, len(path)-2)
            j = np.random.randint(i+2, len(path))

            if self.check_segment_collision(path[i], path[j]):
                continue

            if j - i > 1:
                path = path[:i+1] + path[j:]

        return path

    def check_segment_collision(self, q1, q2):
        """
        Checks for collisions along a path segment.
        """
        dist = np.linalg.norm(q2 - q1)
        steps = max(int(dist / 0.02), 10)

        for t in np.linspace(0, 1, steps):
            q = q1 + t*(q2 - q1)

            if self.collision(q):
                return True

        return False
