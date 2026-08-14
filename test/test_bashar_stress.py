import numpy as np
from bashar.api import BasharSystem

def run_v2_stress_test():
    print("==================================================")
    print(" 🔥 BASHAR V2.0.0 TRUE ARCHITECTURE STRESS TEST 🔥")
    print("==================================================")

    try:
        robot = BasharSystem("config/profiles/left_arm.json", initial_positions=[0.0, 0.0, 0.0, 0.0, 0.0])
        print("[INIT] BASHAR v2.0.0 Profile loaded successfully.\n")
    except Exception as e:
        print(f"[FATAL ERROR] Init failed: {e}")
        return

    # --- TEST 1: PROXIMAL REPULSION (Validating Bug #3 Fix) ---
    print("[TEST 1] Whole-Arm Proximal Repulsion (Manual Mode)")
    # We command ZERO movement. But we place an obstacle right near the base/elbow.
    # If the _checkpoint_positions() fix works, the APF will force the upstream joints to move away.
    robot.update_state([0.0, 0.0, 0.0, 0.0, 0.0])
    obstacles_mid = [[0.05, 0.05, 0.1]] # Obstacle near the lower links
    
    safe_joints = robot.manual_step([0.0, 0.0, 0.0, 0.0, 0.0], obstacles=obstacles_mid)
    
    if np.any(np.abs(safe_joints) > 1e-4):
        print(f"  -> [PASS] Arm auto-repulsed from proximal obstacle! Joints shifted to: {np.round(safe_joints, 4)}\n")
    else:
        print("  -> [FAIL] Arm ignored mid-chain obstacle (Tip-only check might still be active).\n")

    # --- TEST 2: THE QUANTUM LEAP (Testing the Safety Note limitation) ---
    print("[TEST 2] The Tunneling Effect (Manual Mode)")
    # The docs explicitly warn: "No tunneling protection. Fast motion can pass through."
    # Let's try to teleport the arm past an obstacle by sending a massive delta.
    robot.update_state([0.0, 0.0, 0.0, 0.0, 0.0])
    massive_dtheta = [3.14, 0.0, 0.0, 0.0, 0.0]
    obstacle_in_path = [[1.0, 0.0, 0.0]] # Right in the middle of the sweep
    
    safe_joints = robot.manual_step(massive_dtheta, obstacles=obstacle_in_path)
    if np.allclose(safe_joints, massive_dtheta, atol=0.1):
        print(f"  -> [EXPECTED] Arm tunneled through the obstacle as documented! Result: {np.round(safe_joints, 2)}\n")
    else:
        print(f"  -> [SURPRISE] Guard somehow blocked the teleport! Result: {np.round(safe_joints, 2)}\n")

    # --- TEST 3: DLS SINGULARITY LOCK (Auto Mode) ---
    print("[TEST 3] Damped Least Squares Singularity Check (Auto Mode)")
    # Request auto_step to reach an impossible point straight down through its own base/origin.
    # Without the λ=0.05 damping, this creates a divide-by-zero NaN explosion.
    robot.update_state([0.0, 0.0, 0.0, 0.0, 0.0])
    target_singularity = [0.0, 0.0, -1.0]
    
    try:
        new_joints, reached = robot.auto_step(target_singularity, obstacles=[])
        if np.any(np.isnan(new_joints)):
            print("  -> [FAIL] DLS failed. NaNs detected.\n")
        else:
            print(f"  -> [PASS] DLS absorbed the singularity smoothly. Output: {np.round(new_joints, 4)}\n")
    except Exception as e:
        print(f"  -> [FAIL] Math crashed at singularity: {e}\n")

    # --- TEST 4: THE APF LOCAL MINIMUM TRAP (Auto Mode Loop) ---
    print("[TEST 4] APF Local Minimum Escape (Auto Mode)")
    # We put an obstacle directly between the tip and the target to see if the APF 
    # repulsive force perfectly cancels out the IK attractive force (getting stuck).
    robot.update_state([0.0, 0.0, 0.0, 0.0, 0.0])
    target = [0.3, 0.0, 0.3]
    trap_obs = [[0.15, 0.0, 0.15]] # Perfectly inline
    
    print("  -> Simulating 10 control ticks...")
    stuck = True
    for i in range(10):
        new_joints, reached = robot.auto_step(target, obstacles=trap_obs)
        robot.update_state(new_joints)  # Correctly syncing absolute state
        tip = robot.get_tip_position()
        
        if reached:
            print(f"     Tick {i+1}: Escaped the trap and reached target! Tip: {np.round(tip, 3)}")
            stuck = False
            break
            
    if stuck:
        final_tip = robot.get_tip_position()
        print(f"  -> [STRESS RESULT] Arm settled in an APF local minimum at tip {np.round(final_tip, 3)}.")
        print("     (This is normal for APF; requires Brain-level path planning to break the symmetry).\n")

    print("==================================================")
    print("               STRESS TEST COMPLETE               ")
    print("==================================================")

if __name__ == "__main__":
    run_v2_stress_test()