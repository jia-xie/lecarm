"""Example usage of LeCARM robot arm with abstraction layer."""

import time
from lecarm.robot_arm import RobotArm


def main():
    print("LeCARM Robot Arm Control - Simulation")
    print("=" * 50)
    
    # Use simulation mode
    print("\nInitializing MuJoCo simulation...")
    robot = RobotArm(mode="sim", headless=False)
    
    if not robot.connect():
        print("Failed to connect to simulation")
        return
    
    print("Connected to simulation")
    
    # Enable gravity compensation
    print("\nEnabling gravity compensation...")
    robot.enable_gravity_compensation(enable=True)
    
    # Move to home position
    print("\nMoving to home position...")
    robot.move_to_home()
    
    # Run simulation for a bit to see the movement
    for _ in range(100):
        robot.step()
        time.sleep(0.01)
    
    # Example: Move to a specific position
    print("\nMoving to target position...")
    target_positions = [0.5, -0.3, 0.2, 0.0, 0.5, 0.0]
    robot.move_to_position(target_positions, duration=2.0)
    
    # Get current positions
    positions = robot.get_joint_positions()
    print(f"\nCurrent joint positions: {positions}")
    
    # Run simulation for a bit more
    print("\nRunning simulation for 2 more seconds...")
    for _ in range(200):
        robot.step()
        time.sleep(0.01)
    
    print("\nDisconnecting...")
    robot.disconnect()
    print("Done!")


if __name__ == "__main__":
    main()
