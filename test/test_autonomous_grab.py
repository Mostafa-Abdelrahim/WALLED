import numpy as np
from bashar.api import BasharSystem

def run_obstacle_avoidance_test():
    print("========================================")
    print("    BASHAR AUTONOMOUS OBSTACLE TEST     ")
    print("========================================")

    try:
        left_arm = BasharSystem("config/profiles/left_arm.json")
        print("[PASS] Left Arm BASHAR Engine loaded successfully.")
    except Exception as e:
        print(f"[FAIL] Could not load profile: {e}")
        return

    # 1. Reachable target object coordinates [x, y, z] within the workspace arc
    target_object_coords = np.array([0.18, 0.05, 0.12])
    
    # 2. Obstacle placed near the approach path
    obstacles = [
        {"position": [0.17, 0.03, 0.10], "radius": 0.04}
    ]

    print(f"\n[BRAIN] Target Object: {target_object_coords.tolist()}")
    print(f"[BRAIN] Active Obstacles in Workspace: {obstacles}")
    print("[BRAIN] Entering autonomous reaching loop with smooth gain control...\n")

    current_joints = np.zeros(5)
    max_iterations = 25
    reached_threshold = 0.025  # 2.5 cm tolerance
    step_gain = 0.2            # Smooth proportional scaling to prevent saturation

    joint_limits = [
        [-0.70, 0.7854],
        [-0.70, 0.35],
        [-0.70, 0.45],
        [-3.14, 3.14],
        [0.00,  0.65]
    ]

    for step_idx in range(max_iterations):
        if hasattr(left_arm, 'update_state'):
            left_arm.update_state(current_joints.tolist())

        tip_pos = np.array(left_arm.get_tip_position())
        distance_to_target = np.linalg.norm(tip_pos - target_object_coords)
        
        print(f"--- Iteration {step_idx + 1} ---")
        print(f"Current Tip Position : {tip_pos.round(4).tolist()}")
        print(f"Distance to Target   : {distance_to_target:.4f} meters")

        if distance_to_target < reached_threshold:
            print("\n[SUCCESS] Target reached within grabbing tolerance! Closing gripper.")
            break

        try:
            solution_step, collision_flag = left_arm.auto_step(
                target_object_coords, 
                obstacles=obstacles
            )
        except TypeError:
            solution_step, collision_flag = left_arm.auto_step(target_object_coords), False

        if collision_flag:
            print("[WARNING] BASHAR Guard triggered: Obstacle proximity detected!")

        # Apply scaled step to ensure smooth convergence without limit saturation
        scaled_step = np.array(solution_step) * step_gain
        current_joints += scaled_step
        
        for i in range(len(current_joints)):
            lower, upper = joint_limits[i]
            current_joints[i] = max(lower, min(current_joints[i], upper))

        print(f"Applied Scaled Step  : {scaled_step.round(4).tolist()}")
        print(f"Clamped Joint State  : {current_joints.round(4).tolist()}\n")

    else:
        print("\n[INFO] Reached max iterations without satisfying distance threshold.")

    print("========================================")
    print("    OBSTACLE AVOIDANCE TEST COMPLETE    ")
    print("========================================")

if __name__ == "__main__":
    run_obstacle_avoidance_test()