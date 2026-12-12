import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import threading
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import sys
import select
import termios
import tty
import time
import numpy as np
import logging

logging.basicConfig(level=logging.INFO, format='%(message)s')
from bashar.api import BasharSystem

class WalledBrain(Node):
    def __init__(self):
        super().__init__('walled_brain')
        self.get_logger().info("Booting WALLED Brain (BASHAR v2.0.0 Integrated)...")
        
        self.left_arm = BasharSystem("config/profiles/left_arm.json")
        self.right_arm = BasharSystem("config/profiles/right_arm.json")
        
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.left_arm_pub = self.create_publisher(JointTrajectory, '/left_arm_controller/joint_trajectory', 10)
        self.right_arm_pub = self.create_publisher(JointTrajectory, '/right_arm_controller/joint_trajectory', 10)

        self.speed = 0.5
        self.turn = 1.0
        self.joint_step = 0.05
        
        self.left_joint_positions = np.zeros(5)
        self.right_joint_positions = np.zeros(5)
        
        self.right_joint_names = ['right_joint_1', 'right_joint_2', 'right_joint_3', 'right_joint_4', 'right_joint_6']
        self.left_joint_names = ['left_joint_1', 'left_joint_2', 'left_joint_3', 'left_joint_4', 'left_joint_6']
        
        # J4 is restricted to [-1.0, 1.0] to prevent the backward-folding mechanical singularity
        self.joint_limits = [
            [-0.785, 0.785], [-0.80, 0.35], [-0.77, 0.45], [-1.0, 1.0], [0.00,  0.65]
        ]
        
        self.mode = "MANUAL"

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

    def _spin_loop(self):
        while rclpy.ok():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def apply_joint_delta(self, positions, joint_idx, delta):
        positions[joint_idx] += delta
        for i in range(len(positions)):
            positions[i] = max(self.joint_limits[i][0], min(positions[i], self.joint_limits[i][1]))
        return positions

    def publish_single_point(self, publisher, joint_names, positions):
        traj = JointTrajectory()
        traj.joint_names = joint_names
        point = JointTrajectoryPoint()
        point.positions = positions.tolist()
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 100_000_000 
        traj.points.append(point)
        publisher.publish(traj)

    # --- COORDINATE FRAME TRANSFORMERS ---
    def world_to_local(self, world_xyz):
        dx = world_xyz[0] - self.robot_x
        dy = world_xyz[1] - self.robot_y
        c = math.cos(self.robot_yaw)
        s = math.sin(self.robot_yaw)
        bx = dx * c + dy * s
        by = -dx * s + dy * c
        bz = world_xyz[2]

        arm_x = -by
        arm_y = 0.23 - bz
        arm_z = bx - 0.15
        return [arm_x, arm_y, arm_z]

    def local_to_world(self, arm_xyz):
        bx = 0.15 + arm_xyz[2]
        by = -arm_xyz[0]
        bz = 0.23 - arm_xyz[1]

        c = math.cos(self.robot_yaw)
        s = math.sin(self.robot_yaw)
        world_x = self.robot_x + (bx * c - by * s)
        world_y = self.robot_y + (bx * s + by * c)
        world_z = bz
        return [world_x, world_y, world_z]
    # -------------------------------------

    def execute_auto_reach(self, target_coords, obstacles, scenario_name):
        logging.info(f"\n==================================================")
        logging.info(f"[BRAIN] Executing Auto Scenario: {scenario_name}")
        logging.info(f"Target (Global): {target_coords} | Obstacles: {len(obstacles)}")
        
        # Translate Global to Local for BASHAR
        local_target = self.world_to_local(target_coords)
        local_obstacles = [{"position": self.world_to_local(obs["position"]), "radius": obs["radius"]} for obs in obstacles]
        logging.info(f"Target (Local to Arm): {np.round(local_target, 3).tolist()}")
        logging.info(f"==================================================")
        
        current_state = np.copy(self.left_joint_positions)
        if hasattr(self.left_arm, 'update_state'):
            self.left_arm.update_state(current_state.tolist())

        # 1. Fast Reachability Guardrail
        if not self.left_arm.is_reachable(list(local_target)):
            logging.warning(" -> [BRAIN v3] Target rejected by is_reachable() guardrail. Aborting safely.")
            return

        # 2. Global C-Space Path Planning (RRT-Connect + Shortcutting + Spline)
        t0 = time.perf_counter()
        result = self.left_arm.plan_path(
            target_xyz=list(local_target),
            obstacles=local_obstacles,
            smooth=True,
        )
        plan_ms = (time.perf_counter() - t0) * 1000.0

        logging.info(
            f" -> [BRAIN v3] Plan {result.status} in {plan_ms:.1f} ms | "
            f"Waypoints: {len(result.path) if result.path else 0} | "
            f"Length: {result.path_length:.3f} rad | "
            f"Min Clearance: {result.min_clearance:.4f} m | {result.message}"
        )
        if not result.success:
            logging.warning(" -> [BRAIN v3] Planning failed. Arm holding current position.")
            return

        # 3. Closed-Loop S-Curve Path Following
        dt = 0.05
        max_steps = 600
        for step in range(max_steps):
            positions, velocities, reached = self.left_arm.follow_path_step(
                dt=dt,
                obstacles=local_obstacles,
            )
            current_state = np.clip(
                np.array(positions, dtype=float),
                [lim[0] for lim in self.joint_limits],
                [lim[1] for lim in self.joint_limits],
            )
            if hasattr(self.left_arm, 'update_state'):
                self.left_arm.update_state(current_state.tolist())

            self.publish_single_point(self.left_arm_pub, self.left_joint_names, current_state)
            if reached:
                final_clear = self.left_arm.get_min_clearance(local_obstacles) if local_obstacles else float("inf")
                logging.info(
                    f" -> [BRAIN v3] Goal reached in {step + 1} steps ({(step + 1) * dt:.2f} s) | "
                    f"Final Clearance: {final_clear:.4f} m"
                )
                break
            time.sleep(dt)
            # -----------------------------------
            
            if reached:
                logging.info(f" -> [SUCCESS] Path computed and executed cleanly in {i+1} iterations.")
                break
        else:
            logging.warning(f" -> [WARNING] Max iterations ({max_iters}) reached before convergence.")

        # Re-translate Local final tip back to Global for debugging
        final_tip_local = self.left_arm.get_tip_position()
        final_tip_global = self.local_to_world(final_tip_local)
        final_dist = np.linalg.norm(np.array(final_tip_global) - np.array(target_coords))
        
        logging.info(f"\n--- COMPUTATION RESULTS ---")
        logging.info(f"Final Joint State  : {np.round(current_state, 4).tolist()}")
        logging.info(f"Final Tip (Global) : {np.round(final_tip_global, 4).tolist()}")
        logging.info(f"Distance to Target : {final_dist:.4f} meters")
        logging.info(f"---------------------------\n")

        self.left_joint_positions = current_state

    def print_menu(self):
        print(f"""
        -------------------------------------------
        WALLED TELEOP  |  CURRENT MODE: [{self.mode}]
        -------------------------------------------
        [M] - Switch to MANUAL Mode
        [A] - Switch to AUTO Mode
        [Q] - Quit
        
        MANUAL CONTROLS:
          Base: W/S (Fwd/Rev), A/D (Turn)
          Right Arm: 
            J1 (Pan):   R / F
            J2 (Lift):  T / G
            J3 (Elbow): Y / H
            J4 (Wrist): U / J
          Left Arm:  
            J1 (Pan):   I / K
            J2 (Lift):  O / L
            J3 (Elbow): P / ;
            J4 (Wrist): [ / '
          
        AUTO CONTROLS (Left Arm):
          [1] - Target 1: Optimal Reach (-Y Space)
          [2] - Target 2: Trap Avoidance (-Y Gate)
          [3] - Target 3: Deep Space (Out of reach)
        -------------------------------------------
        """)

    def run(self):
        self.settings = termios.tcgetattr(sys.stdin)
        self.print_menu()

        try:
            while rclpy.ok():
                key = self.get_key()
                
                if key == 'q' or key == '\x03': break
                elif key == 'm': 
                    self.mode = "MANUAL"
                    self.print_menu()
                elif key == 'a': 
                    self.mode = "AUTO"
                    self.print_menu()

                if self.mode == "AUTO":
                    if key == '1':
                        self.execute_auto_reach([0.20, -0.20, 0.25], [], "Optimal Target")
                    elif key == '2':
                        obstacles = [
                            {"position": [0.21, -0.26, 0.25], "radius": 0.04},
                            {"position": [0.09, -0.26, 0.25], "radius": 0.04}
                        ]
                        self.execute_auto_reach([0.15, -0.32, 0.25], obstacles, "Trap Avoidance")
                    elif key == '3':
                        self.execute_auto_reach([0.15, -1.0, 0.50], [], "Deep Space")

                elif self.mode == "MANUAL":
                    twist = Twist()
                    right_idx, right_delta = None, None
                    left_idx, left_delta = None, None
                    action_msg = ""

                    if key == 'w': twist.linear.x = self.speed; action_msg = "Base Forward"
                    elif key == 's': twist.linear.x = -self.speed; action_msg = "Base Reverse"
                    elif key == 'a': twist.angular.z = self.turn; action_msg = "Base Turn Left"
                    elif key == 'd': twist.angular.z = -self.turn; action_msg = "Base Turn Right"
                    
                    elif key == 'r': right_idx, right_delta = 0, self.joint_step; action_msg = "Right J1 (Pan) [+]"
                    elif key == 'f': right_idx, right_delta = 0, -self.joint_step; action_msg = "Right J1 (Pan) [-]"
                    elif key == 't': right_idx, right_delta = 1, self.joint_step; action_msg = "Right J2 (Lift) [+]"
                    elif key == 'g': right_idx, right_delta = 1, -self.joint_step; action_msg = "Right J2 (Lift) [-]"
                    elif key == 'y': right_idx, right_delta = 2, self.joint_step; action_msg = "Right J3 (Elbow) [+]"
                    elif key == 'h': right_idx, right_delta = 2, -self.joint_step; action_msg = "Right J3 (Elbow) [-]"
                    elif key == 'u': right_idx, right_delta = 3, self.joint_step; action_msg = "Right J4 (Wrist) [+]"
                    elif key == 'j': right_idx, right_delta = 3, -self.joint_step; action_msg = "Right J4 (Wrist) [-]"
                    
                    elif key == 'i': left_idx, left_delta = 0, self.joint_step; action_msg = "Left J1 (Pan) [+]"
                    elif key == 'k': left_idx, left_delta = 0, -self.joint_step; action_msg = "Left J1 (Pan) [-]"
                    elif key == 'o': left_idx, left_delta = 1, self.joint_step; action_msg = "Left J2 (Lift) [+]"
                    elif key == 'l': left_idx, left_delta = 1, -self.joint_step; action_msg = "Left J2 (Lift) [-]"
                    elif key == 'p': left_idx, left_delta = 2, self.joint_step; action_msg = "Left J3 (Elbow) [+]"
                    elif key == ';': left_idx, left_delta = 2, -self.joint_step; action_msg = "Left J3 (Elbow) [-]"
                    elif key == '[': left_idx, left_delta = 3, self.joint_step; action_msg = "Left J4 (Wrist) [+]"
                    elif key == '\'': left_idx, left_delta = 3, -self.joint_step; action_msg = "Left J4 (Wrist) [-]"

                    if action_msg:
                        logging.info(f"[MANUAL] Command: {action_msg} (Key: '{key}')")

                    if right_delta is not None:
                        self.right_joint_positions = self.apply_joint_delta(self.right_joint_positions, right_idx, right_delta)
                        logging.info(f" -> Right Arm Joints: {np.round(self.right_joint_positions, 3).tolist()}")
                        self.publish_single_point(self.right_arm_pub, self.right_joint_names, self.right_joint_positions)
                    
                    if left_delta is not None:
                        self.left_joint_positions = self.apply_joint_delta(self.left_joint_positions, left_idx, left_delta)
                        logging.info(f" -> Left Arm Joints: {np.round(self.left_joint_positions, 3).tolist()}")
                        self.publish_single_point(self.left_arm_pub, self.left_joint_names, self.left_joint_positions)
                    
                    self.cmd_vel_pub.publish(twist)

        except Exception as e:
            logging.error(f"Runtime Exception: {e}")
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            self.cmd_vel_pub.publish(Twist())

def main(args=None):
    rclpy.init(args=args)
    node = WalledBrain()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()