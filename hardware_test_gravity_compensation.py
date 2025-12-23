"""Motor state monitor - continuously print state of 6 motors with gravity compensation."""

import time
import can
import mujoco
from pathlib import Path
from typing import List, Optional
from damiao_motor import DaMiaoController, DaMiaoMotor


class GravityCompensationCalculator:
    """Calculate gravity compensation torques using MuJoCo inverse dynamics."""
    
    def __init__(self, robot_xml_path: Optional[str] = None):
        """
        Initialize MuJoCo model for gravity compensation calculation.
        
        Args:
            robot_xml_path: Path to robot.xml file. If None, uses default.
        """
        if robot_xml_path is None:
            robot_xml_path = str(Path(__file__).parent / "lecarm" / "robot.xml")
        
        try:
            self.model = mujoco.MjModel.from_xml_path(robot_xml_path)
            self.data = mujoco.MjData(self.model)
            print(f"Loaded MuJoCo model from: {robot_xml_path}")
        except Exception as e:
            raise RuntimeError(f"Failed to load MuJoCo model from {robot_xml_path}: {e}")
    
    def calculate_gravity_torques(self, joint_positions: List[float]) -> List[float]:
        """
        Calculate gravity compensation torques using MuJoCo inverse dynamics.
        
        Args:
            joint_positions: List of 6 joint positions in radians
        
        Returns:
            List of gravity compensation torques for each joint
        """
        if len(joint_positions) != 6:
            raise ValueError(f"Expected 6 joint positions, got {len(joint_positions)}")
        
        # Set joint positions
        self.data.qpos[:6] = joint_positions
        
        # Set velocities and accelerations to zero to compute gravity-only torques
        self.data.qvel[:6] = 0.0
        self.data.qacc[:6] = 0.0
        
        # Forward kinematics to update positions
        mujoco.mj_forward(self.model, self.data)
        
        # Compute inverse dynamics (torques needed to maintain current state with zero motion)
        # This gives us the torques including gravity
        mujoco.mj_inverse(self.model, self.data)
        
        # Get the computed torques (these include gravity compensation)
        gravity_torques = self.data.qfrc_inverse[:6].copy()
        
        return gravity_torques.tolist()


class MotorStateMonitor:
    """Monitor and print states of 6 motors."""
    
    def __init__(
        self,
        can_interface: str = "can_leader_l",
        motor_ids: List[int] = None,
        feedback_ids: List[int] = None,
        bitrate: int = 1000000
    ):
        """
        Initialize motor state monitor.
        
        Args:
            can_interface: CAN interface name
            motor_ids: List of motor CAN IDs (default: [1, 2, 3, 4, 5, 6])
            feedback_ids: List of feedback IDs (default: same as motor_ids)
            bitrate: CAN bus bitrate
        """
        self.can_interface = can_interface
        self.motor_ids = motor_ids or [1, 2, 3, 4, 5, 6]
        self.feedback_ids = feedback_ids or self.motor_ids.copy()
        self.bitrate = bitrate
        
        self.bus = None
        self.motors: List[Optional[DaMiaoMotor]] = [None] * 6
        self.controller = DaMiaoController(channel=self.can_interface)
        self.gravity_calculator = None  # Will be initialized when needed
    
    def connect(self) -> bool:
        """Connect to CAN bus and initialize motors."""
        try:
            print(f"Connecting to CAN interface: {self.can_interface}")
            self.bus = can.interface.Bus(
                channel=self.can_interface,
                bustype='socketcan',
                bitrate=self.bitrate
            )
            
            print("Initializing motors...")
            for i, (motor_id, feedback_id) in enumerate(zip(self.motor_ids, self.feedback_ids)):
                try:
                    motor = self.controller.add_motor(motor_id, feedback_id)
                    motor.enable()
                    self.motors[i] = motor
                    print(f"  Motor {i+1}: ID={motor_id}, Feedback ID={feedback_id} - Connected")
                except Exception as e:
                    print(f"  Motor {i+1}: Failed to connect - {e}")
                    return False
            
            print("All motors connected successfully!")
            return True
        except Exception as e:
            print(f"Failed to connect to CAN bus: {e}")
            return False
    
    def disconnect(self) -> None:
        """Disconnect from motors and CAN bus."""
        print("\nDisconnecting motors...")
        for motor in self.motors:
            if motor is not None:
                try:
                    motor.disable()
                except Exception:
                    pass
        
        if self.bus:
            self.bus.shutdown()
        
        self.bus = None
        self.motors = [None] * 6
    
    def read_motor_states(self) -> Optional[List[dict]]:
        """
        Read current states from all motors.
        
        Returns:
            List of motor state dictionaries, or None if failed
        """
        states = []
        
        for i, motor in enumerate(self.motors):
            if motor is None:
                return None
            
            try:
                # Get state directly (automatically updated)
                state = motor.get_states()
                states.append(state)
            except Exception as e:
                print(f"  Motor {i+1}: Failed to read state - {e}")
                return None
        
        return states
    
    def print_motor_states(self, states: List[dict], gravity_torques: Optional[List[float]] = None) -> None:
        """Print formatted motor states with gravity compensation."""
        print("\n" + "="*95)
        print(f"{'M':<3} {'ID':<4} {'Pos(rad)':<10} {'Vel(rad/s)':<11} {'Torq(Nm)':<10} {'Grav(Nm)':<10} {'Stat':<6} {'Tmos':<6} {'Trot':<6}")
        print("-"*95)
        
        for i, state in enumerate(states):
            motor_id = state.get('can_id', self.motor_ids[i])
            pos = state.get('pos', 0.0)
            vel = state.get('vel', 0.0)
            torq = state.get('torq', 0.0)
            status = str(state.get('status', 'UNKNOWN'))[:5]  # Truncate status
            temp_mos = state.get('t_mos', 0.0)
            temp_rotor = state.get('t_rotor', 0.0)
            
            gravity_torque = gravity_torques[i] if gravity_torques and i < len(gravity_torques) else 0.0
            
            print(f"{i+1:<3} {motor_id:<4} {pos:>9.3f} {vel:>10.3f} {torq:>9.3f} {gravity_torque:>9.3f} {status:<6} {temp_mos:>5.1f} {temp_rotor:>5.1f}")
        
        print("="*95)
    
    def run_monitor(self, update_rate_hz: float = 200.0) -> None:
        """
        Continuously monitor and print motor states with gravity compensation.
        
        Args:
            update_rate_hz: Update rate in Hz (default: 200)
        """
        # Initialize gravity compensation calculator
        if self.gravity_calculator is None:
            print("Initializing MuJoCo model for gravity compensation...")
            try:
                self.gravity_calculator = GravityCompensationCalculator()
            except Exception as e:
                print(f"Warning: Failed to initialize gravity calculator: {e}")
                print("Continuing without gravity compensation...")
        
        period = 1.0 / update_rate_hz
        print(f"\nStarting motor state monitor at {update_rate_hz} Hz")
        print("Press Ctrl+C to stop\n")
        
        try:
            # Send initial zero commands
            for motor in self.motors:
                motor.send_cmd(target_position=0.0, target_velocity=0.0, stiffness=0.0, damping=0.0, feedforward_torque=0.0, control_mode="MIT")
                time.sleep(0.005)
            
            while True:
                loop_start = time.time()
                
                # Send zero commands
                for motor in self.motors:
                    motor.send_cmd(target_position=0.0, target_velocity=0.0, stiffness=0.0, damping=0.0, feedforward_torque=0.0, control_mode="MIT")
                    time.sleep(0.005)
                
                # Read motor states
                states = self.read_motor_states()
                if states is None:
                    print("Warning: Failed to read motor states")
                    time.sleep(period)
                    continue
                
                # Calculate gravity compensation torques
                gravity_torques = None
                if self.gravity_calculator is not None:
                    try:
                        # Extract joint positions
                        joint_positions = [state.get('pos', 0.0) for state in states]
                        gravity_torques = self.gravity_calculator.calculate_gravity_torques(joint_positions)
                    except Exception as e:
                        print(f"Warning: Failed to calculate gravity torques: {e}")
                
                # Print states with gravity compensation
                self.print_motor_states(states, gravity_torques)
                
                # Maintain update rate
                elapsed = time.time() - loop_start
                sleep_time = period - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
        
        except KeyboardInterrupt:
            print("\n\nMonitor stopped by user")
    
    def run(self) -> None:
        """Run the complete monitor."""
        print("="*60)
        print("MOTOR STATE MONITOR")
        print("="*60)
        
        # Connect
        if not self.connect():
            print("Failed to connect. Exiting.")
            return
        
        try:
            # Run monitor
            self.run_monitor()
            
        except KeyboardInterrupt:
            print("\n\nMonitor interrupted by user")
        except Exception as e:
            print(f"\nError during monitoring: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self.disconnect()
            print("\nDisconnected from hardware")


def main():
    """Main function."""
    import argparse
    
    parser = argparse.ArgumentParser(description="Motor state monitor")
    parser.add_argument(
        "--can-interface",
        type=str,
        default="can_leader_l",
        help="CAN interface name (default: can_leader_l)"
    )
    parser.add_argument(
        "--motor-ids",
        type=int,
        nargs=6,
        default=[1, 2, 3, 4, 5, 6],
        help="Motor CAN IDs for joints 1-6 (default: 1 2 3 4 5 6)"
    )
    parser.add_argument(
        "--feedback-ids",
        type=int,
        nargs=6,
        default=None,
        help="Feedback IDs (default: same as motor-ids)"
    )
    parser.add_argument(
        "--bitrate",
        type=int,
        default=1000000,
        help="CAN bus bitrate (default: 1000000)"
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=10.0,
        help="Update rate in Hz (default: 10)"
    )
    
    args = parser.parse_args()
    
    monitor = MotorStateMonitor(
        can_interface=args.can_interface,
        motor_ids=args.motor_ids,
        feedback_ids=args.feedback_ids,
        bitrate=args.bitrate
    )
    
    monitor.run()


if __name__ == "__main__":
    main()

