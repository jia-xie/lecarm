"""Motor state monitor - continuously print state of 6 motors with gravity compensation."""

import time
import can
from pathlib import Path
from typing import List, Optional
from damiao_motor import DaMiaoController, DaMiaoMotor
import numpy as np
from util.mujoco_utils import MuJoCoKDL


class MotorStateMonitor:
    """Monitor and print states of 6 motors."""
    
    def __init__(
        self,
        can_interface: str = "can_leader_l",
        motor_ids: List[int] = None,
        feedback_ids: List[int] = None,
        bitrate: int = 1000000,
        gravity_coefficients: List[float] = None
    ):
        """
        Initialize motor state monitor.
        
        Args:
            can_interface: CAN interface name
            motor_ids: List of motor CAN IDs (default: [1, 2, 3, 4, 5, 6])
            feedback_ids: List of feedback IDs (default: same as motor_ids)
            bitrate: CAN bus bitrate
            gravity_coefficients: List of 6 gravity compensation coefficients (default: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        """
        self.can_interface = can_interface
        self.motor_ids = motor_ids or [1, 2, 3, 4, 5, 6]
        self.feedback_ids = feedback_ids or self.motor_ids.copy()
        self.bitrate = bitrate
        
        # Gravity compensation coefficients (one per joint)
        if gravity_coefficients is None:
            self.gravity_coefficients = [1.0, 1.0, 0.8, 2.35, 1.0, 1.0]
        else:
            if len(gravity_coefficients) != 6:
                raise ValueError(f"Expected 6 gravity coefficients, got {len(gravity_coefficients)}")
            self.gravity_coefficients = gravity_coefficients
        
        self.bus = None
        self.motors: List[Optional[DaMiaoMotor]] = [None] * 6
        self.controller = DaMiaoController(channel=self.can_interface)
        self.mujoco_kdl = None  # Will be initialized when needed
    
    def connect(self) -> bool:
        """Connect to CAN bus and initialize motors."""
        try:
            print(f"Connecting to CAN interface: {self.can_interface}")
            self.bus = can.interface.Bus(
                channel=self.can_interface,
                interface='socketcan',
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
        # print("\n" + "="*95)
        # print(f"{'M':<3} {'ID':<4} {'Pos(rad)':<10} {'Vel(rad/s)':<11} {'Torq(Nm)':<10} {'Grav(Nm)':<10} {'Stat':<6} {'Tmos':<6} {'Trot':<6}")
        # print("-"*95)
        
        # for i, state in enumerate(states):
        #     motor_id = state.get('can_id', self.motor_ids[i])
        #     pos = state.get('pos', 0.0)
        #     vel = state.get('vel', 0.0)
        #     torq = state.get('torq', 0.0)
        #     status = str(state.get('status', 'UNKNOWN'))[:5]  # Truncate status
        #     temp_mos = state.get('t_mos', 0.0)
        #     temp_rotor = state.get('t_rotor', 0.0)
            
        #     gravity_torque = gravity_torques[i] if gravity_torques and i < len(gravity_torques) else 0.0
            
        #     print(f"{i+1:<3} {motor_id:<4} {pos:>9.3f} {vel:>10.3f} {torq:>9.3f} {gravity_torque:>9.3f} {status:<6} {temp_mos:>5.1f} {temp_rotor:>5.1f}")
        
        # print("="*95)
        
        # Print detailed state for joint 4
        if len(states) > 3:
            joint_4_state = states[3]
            joint_4_gravity = gravity_torques[3] if gravity_torques and len(gravity_torques) > 3 else 0.0
            # print(f"\nJoint 4 Details:")
            # print(f"  Position: {joint_4_state.get('pos', 0.0):.6f} rad ({np.degrees(joint_4_state.get('pos', 0.0)):.3f} deg)")
            # print(f"  Velocity: {joint_4_state.get('vel', 0.0):.6f} rad/s")
            print(f"  Torque: {joint_4_state.get('torq', 0.0):.6f} N⋅m  Gravity Compensation: {joint_4_gravity:.6f} N⋅m")
            # print(f"")
            # print(f"  Status: {joint_4_state.get('status', 'UNKNOWN')}")
            # print(f"  MOSFET Temp: {joint_4_state.get('t_mos', 0.0):.1f} °C")
            # print(f"  Rotor Temp: {joint_4_state.get('t_rotor', 0.0):.1f} °C")
            # print(f"  Motor ID: {joint_4_state.get('can_id', self.motor_ids[3])}")
    
    def run_monitor(self, update_rate_hz: float = 200.0) -> None:
        """
        Continuously monitor and print motor states with gravity compensation.
        
        Args:
            update_rate_hz: Update rate in Hz (default: 200)
        """
        # Initialize MuJoCo KDL for gravity compensation
        if self.mujoco_kdl is None:
            print("Initializing MuJoCo model for gravity compensation...")
            try:
                robot_xml_path = str(Path(__file__).parent / "lecarm" / "robot.xml")
                self.mujoco_kdl = MuJoCoKDL(robot_xml_path)
                print(f"Loaded MuJoCo model from: {robot_xml_path}")
            except Exception as e:
                print(f"Warning: Failed to initialize MuJoCo KDL: {e}")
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
                
                # Read motor states first
                states = self.read_motor_states()
                if states is None:
                    print("Warning: Failed to read motor states")
                    time.sleep(period)
                    continue
                
                # Calculate gravity compensation torques
                gravity_torques = None
                if self.mujoco_kdl is not None:
                    try:
                        # Extract joint positions
                        joint_positions = np.array([state.get('pos', 0.0) for state in states])
                        # Compute inverse dynamics with zero velocities and accelerations (gravity only)
                        qdot = np.zeros(6)
                        qdotdot = np.zeros(6)
                        raw_gravity_torques = self.mujoco_kdl.compute_inverse_dynamics(
                            joint_positions, qdot, qdotdot
                        )
                        # Apply gravity compensation coefficients
                        gravity_torques = (raw_gravity_torques * np.array(self.gravity_coefficients)).tolist()
                    except Exception as e:
                        print(f"Warning: Failed to calculate gravity torques: {e}")
                        gravity_torques = [0.0] * 6
                else:
                    gravity_torques = [0.0] * 6
                
                # Send commands with gravity compensation torques
                for i, (motor, torque) in enumerate(zip(self.motors, gravity_torques)):
                    if motor is None:
                        continue
                    try:
                        motor.send_cmd(
                            target_position=0.0,
                            target_velocity=0.0,
                            stiffness=0.0,
                            damping=0.0,
                            feedforward_torque=torque,
                            control_mode="MIT"
                        )
                    except Exception as e:
                        print(f"Warning: Motor {i+1} failed to send command: {e}")
                
                # Small delay between commands
                time.sleep(0.005)
                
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
    parser.add_argument(
        "--gravity-coeffs",
        type=float,
        nargs=6,
        default=None,
        help="Gravity compensation coefficients for joints 1-6 (default: 1.0 1.0 1.0 1.0 1.0 1.0)"
    )
    
    args = parser.parse_args()
    
    monitor = MotorStateMonitor(
        can_interface=args.can_interface,
        motor_ids=args.motor_ids,
        feedback_ids=args.feedback_ids,
        bitrate=args.bitrate,
        gravity_coefficients=args.gravity_coeffs
    )
    
    monitor.run()


if __name__ == "__main__":
    main()

