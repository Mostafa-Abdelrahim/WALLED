import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import sys
import select
import termios
import tty
import numpy as np
import logging

logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s')

from bashar.api import BasharSystem

class WalledBrain(Node):
    def __init__(self):
        super().__init__('walled_brain')
        self.get_logger().info("Booting BASHAR Multi-Spinal Engines...")
        
        # Initialize BASHAR engines for profile verification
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

        # --- HARDWARE & SOFTWARE LIMITS ---
        self.joint_limits = [
            [-0.70, 0.7854],  # Joint 1
            [-0.70, 0.35],    # Joint 2
            [-0.70, 0.45],    # Joint 3
            [-3.14, 3.14],    # Joint 4
            [0.00,  0.65]     # Joint 6 (Claw)
        ]

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def apply_joint_delta(self, positions, joint_idx, delta):
        """Applies a direct delta to a specific joint index and clamps to safety limits."""
        positions[joint_idx] += delta
        
        # Enforce strict bounds per joint
        for i in range(len(positions)):
            lower, upper = self.joint_limits[i]
            positions[i] = max(lower, min(positions[i], upper))
            
        return positions

    def publish_trajectory(self, publisher, joint_names, positions):
        traj = JointTrajectory()
        traj.joint_names = joint_names
        
        point = JointTrajectoryPoint()
        point.positions = positions.tolist()
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 100_000_000 
        
        traj.points.append(point)
        publisher.publish(traj)

    def run(self):
        self.settings = termios.tcgetattr(sys.stdin)
        print("""
        ---------------------------
        WALLED TELEOP (STABLE MODE)
        ---------------------------
        Base: W/S (Fwd/Rev), A/D (Turn)
        
        Right Arm:
            R / F : Joint 1 (+/-)
            T / G : Joint 2 (+/-)
            Y / H : Joint 3 (+/-)
            
        Left Arm:
            U / J : Joint 1 (+/-)
            I / K : Joint 2 (+/-)
            O / L : Joint 3 (+/-)
            
        Press 'Q' to exit.
        ---------------------------
        """)

        try:
            while rclpy.ok():
                key = self.get_key()
                
                twist = Twist()
                right_delta = None
                right_idx = 0
                left_delta = None
                left_idx = 0

                if key == 'q' or key == '\x03':
                    break
                    
                # Base Controls
                elif key == 'w': twist.linear.x = self.speed
                elif key == 's': twist.linear.x = -self.speed
                elif key == 'a': twist.angular.z = self.turn
                elif key == 'd': twist.angular.z = -self.turn
                    
                # Right Arm Mapping (Direct Index Targeting)
                elif key == 'r': right_idx, right_delta = 0,  self.joint_step
                elif key == 'f': right_idx, right_delta = 0, -self.joint_step
                elif key == 't': right_idx, right_delta = 1,  self.joint_step
                elif key == 'g': right_idx, right_delta = 1, -self.joint_step
                elif key == 'y': right_idx, right_delta = 2,  self.joint_step
                elif key == 'h': right_idx, right_delta = 2, -self.joint_step

                # Left Arm Mapping (Direct Index Targeting)
                elif key == 'u': left_idx, left_delta = 0,  self.joint_step
                elif key == 'j': left_idx, left_delta = 0, -self.joint_step
                elif key == 'i': left_idx, left_delta = 1,  self.joint_step
                elif key == 'k': left_idx, left_delta = 1, -self.joint_step
                elif key == 'o': left_idx, left_delta = 2,  self.joint_step
                elif key == 'l': left_idx, left_delta = 2, -self.joint_step

                # Execute Right Arm Update
                if right_delta is not None:
                    self.right_joint_positions = self.apply_joint_delta(
                        self.right_joint_positions, right_idx, right_delta
                    )
                    logging.info(f"Right Arm State: {self.right_joint_positions.tolist()}")
                    self.publish_trajectory(self.right_arm_pub, self.right_joint_names, self.right_joint_positions)

                # Execute Left Arm Update
                if left_delta is not None:
                    self.left_joint_positions = self.apply_joint_delta(
                        self.left_joint_positions, left_idx, left_delta
                    )
                    logging.info(f"Left Arm State: {self.left_joint_positions.tolist()}")
                    self.publish_trajectory(self.left_arm_pub, self.left_joint_names, self.left_joint_positions)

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