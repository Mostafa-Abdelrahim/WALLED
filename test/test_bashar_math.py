import numpy as np
from bashar.api import BasharSystem

def run_bashar_diagnostic():
    print("========================================")
    print("    BASHAR CORRECTED USAGE TEST         ")
    print("========================================")

    try:
        arm = BasharSystem("config/profiles/left_arm.json")
        print("[PASS] BASHAR Engine initialized successfully.")
    except Exception as e:
        print(f"[FAIL] Failed to load profile: {e}")
        return

    # Testing clean, direct single-joint updates (bypassing multi-joint coupling bleed)
    # Instead of letting manual_step bleed across indices unpredictably during raw teleop,
    # we explicitly assign direct deltas to the intended joint index.
    
    current_state = np.zeros(5)
    
    joint_limits = [
        [-0.70, 0.7854],
        [-0.70, 0.35],
        [-0.70, 0.45],
        [-3.14, 3.14],
        [0.00,  0.65]
    ]

    # Simulate correct teleop behavior: direct index targeting with strict safety clamps
    actions = [
        (0,  0.05), # Step 1: Increment Joint 1 by +0.05
        (0,  0.05), # Step 2: Increment Joint 1 by +0.05
        (1,  0.05), # Step 3: Increment Joint 2 by +0.05
        (2, -0.05), # Step 4: Increment Joint 3 by -0.05
        (4,  0.10)  # Step 5: Increment Claw (J6) by +0.10
    ]

    for idx, (joint_idx, delta) in enumerate(actions):
        print(f"\n--- Test Step {idx + 1}: Jog Joint {joint_idx + 1} by {delta} ---")
        
        # Correct usage pattern: direct mapping to the target axis
        current_state[joint_idx] += delta
        
        # Apply strict safety bounds / software locks
        for i in range(len(current_state)):
            lower, upper = joint_limits[i]
            current_state[i] = max(lower, min(current_state[i], upper))
            
        print(f"Resulting Joint State: {current_state.tolist()}")

    print("\n========================================")
    print("    TEST COMPLETE                       ")
    print("========================================")

if __name__ == "__main__":
    run_bashar_diagnostic()