import os
from bashar.api import compile_profile

def build_walled_profiles():
    print("--- Compiling WALLED Arm Profiles for BASHAR ---")
    
    profile_dir = "config/profiles"
    os.makedirs(profile_dir, exist_ok=True)
    
    print("\nExtracting Left Arm Kinematics...")
    left_success = compile_profile(
        model_path="urdf/left_arm.urdf", 
        output_name="left_arm", 
        output_dir=profile_dir,
        verbose=True
    )
    
    print("\nExtracting Right Arm Kinematics...")
    right_success = compile_profile(
        model_path="urdf/right_arm.urdf", 
        output_name="right_arm", 
        output_dir=profile_dir,
        verbose=True
    )
    
    if left_success and right_success:
        print("\n[SUCCESS] Both spinal profiles generated successfully!")
        print(f"Files saved to: {profile_dir}/left_arm.json and {profile_dir}/right_arm.json")
    else:
        print("\n[ERROR] Compilation failed. Check URDF syntax.")

if __name__ == "__main__":
    build_walled_profiles()
