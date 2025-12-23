"""Sync hardware robot with MuJoCo simulation.

This script:
1. Launches MuJoCo simulation
2. Sends zero commands to hardware robot
3. Maps joint positions from hardware to MuJoCo in real-time
"""

import time
import can
import mujoco
import mujoco.viewer
import numpy as np
from pathlib import Path
from typing import List, Optional
from damiao_motor import DaMiaoController, DaMiaoMotor


class HardwareMuJoCoSync:
    """Synchronize hardware robot with MuJoCo simulation."""
    
    def __init__(
        self,
        can_interface: str = "can_leader_l",
        motor_ids: List[int] = None,
        feedback_ids: List[int] = None,
        bitrate: int = 1000000,
        scene_path: Optional[str] = None
    ):
        """
        Initialize hardware-MuJoCo synchronization.
        
        Args:
            can_interface: CAN interface name
            motor_ids: List of motor CAN IDs (default: [1, 2, 3, 4, 5, 6])
            feedback_ids: List of feedback IDs (default: same as motor_ids)
            bitrate: CAN bus bitrate
            scene_path: Path to MuJoCo scene XML. If None, uses default.
        """
        self.can_interface = can_interface
        self.motor_ids = motor_ids or [1, 2, 3, 4, 5, 6]
        self.feedback_ids = feedback_ids or self.motor_ids.copy()
        self.bitrate = bitrate
        
        # MuJoCo setup
        if scene_path is None:
            scene_path = str(Path(__file__).parent / "lecarm" / "scene.xml")
        self.scene_path = scene_path
        
        # Hardware setup
        self.bus = None
        self.motors: List[Optional[DaMiaoMotor]] = [None] * 6
        self.controller = DaMiaoController(channel=self.can_interface)
        
        # MuJoCo setup
        self.model = None
        self.data = None
        self.viewer = None
    
    def connect_hardware(self) -> bool:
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
    
    def connect_mujoco(self) -> bool:
        """Load MuJoCo model and launch viewer."""
        try:
            print(f"Loading MuJoCo model from: {self.scene_path}")
            self.model = mujoco.MjModel.from_xml_path(self.scene_path)
            self.data = mujoco.MjData(self.model)
            
            print("Launching MuJoCo viewer...")
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
            
            print("MuJoCo simulation ready!")
            return True
        except Exception as e:
            print(f"Failed to load MuJoCo model: {e}")
            return False
    
    def disconnect_hardware(self) -> None:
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
    
    def disconnect_mujoco(self) -> None:
        """Close MuJoCo viewer."""
        if self.viewer:
            self.viewer.close()
        self.viewer = None
        self.model = None
        self.data = None
    
    def read_hardware_positions(self) -> Optional[List[float]]:
        """
        Read joint positions from hardware motors.
        
        Returns:
            List of 6 joint positions in radians, or None if failed
        """
        positions = []
        
        for i, motor in enumerate(self.motors):
            if motor is None:
                return None
            
            try:
                state = motor.get_states()
                pos = state.get('pos', 0.0)
                positions.append(pos)
            except Exception as e:
                print(f"Warning: Motor {i+1} failed to read position: {e}")
                return None
        
        return positions
    
    def map_hardware_to_mujoco(self, hardware_positions: List[float]) -> None:
        """
        Map hardware joint positions to MuJoCo simulation.
        
        Args:
            hardware_positions: List of 6 joint positions from hardware (radians)
        """
        if self.data is None or len(hardware_positions) != 6:
            return
        
        # Set joint positions in MuJoCo
        # Note: You may need to adjust the mapping if joint order differs
        self.data.qpos[:6] = hardware_positions
        
        # Update MuJoCo forward kinematics
        mujoco.mj_forward(self.model, self.data)
        
        # Sync viewer
        if self.viewer:
            self.viewer.sync()
    
    def send_zero_commands(self) -> None:
        """Send zero commands to all motors."""
        for motor in self.motors:
            if motor is not None:
                try:
                    motor.send_cmd(
                        target_position=0.0,
                        target_velocity=0.0,
                        stiffness=0.0,
                        damping=0.0,
                        feedforward_torque=0.0,
                        control_mode="MIT"
                    )
                except Exception as e:
                    print(f"Warning: Failed to send zero command: {e}")
    
    def run_sync(self, update_rate_hz: float = 100.0) -> None:
        """
        Run synchronization loop between hardware and MuJoCo.
        
        Args:
            update_rate_hz: Update rate in Hz (default: 100)
        """
        period = 1.0 / update_rate_hz
        print(f"\nStarting hardware-MuJoCo sync at {update_rate_hz} Hz")
        print("Press Ctrl+C to stop\n")
        
        iteration = 0
        start_time = time.time()
        
        try:
            while True:
                loop_start = time.time()
                
                # Send zero commands to hardware
                self.send_zero_commands()
                
                # Read hardware positions
                hardware_positions = self.read_hardware_positions()
                if hardware_positions is None:
                    print("Warning: Failed to read hardware positions")
                    time.sleep(period)
                    continue
                
                # Map to MuJoCo
                self.map_hardware_to_mujoco(hardware_positions)
                
                # Step MuJoCo simulation
                mujoco.mj_step(self.model, self.data)
                
                # Print status every second
                iteration += 1
                if iteration % int(update_rate_hz) == 0:
                    elapsed = time.time() - start_time
                    print(f"[{elapsed:.1f}s] Hardware positions: {[f'{p:.3f}' for p in hardware_positions]}")
                
                # Maintain update rate
                elapsed = time.time() - loop_start
                sleep_time = period - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    if iteration % int(update_rate_hz) == 0:
                        print(f"Warning: Loop running slow. Elapsed: {elapsed*1000:.2f} ms")
        
        except KeyboardInterrupt:
            print("\n\nSync loop stopped by user")
    
    def run(self, update_rate_hz: float = 100.0) -> None:
        """Run the complete synchronization."""
        print("="*60)
        print("HARDWARE-MUJOCO SYNCHRONIZATION")
        print("="*60)
        
        # Connect to hardware
        if not self.connect_hardware():
            print("Failed to connect to hardware. Exiting.")
            return
        
        # Connect to MuJoCo
        if not self.connect_mujoco():
            print("Failed to connect to MuJoCo. Exiting.")
            self.disconnect_hardware()
            return
        
        try:
            # Send initial zero commands
            print("\nSending initial zero commands to hardware...")
            for motor in self.motors:
                motor.send_cmd(
                    target_position=0.0,
                    target_velocity=0.0,
                    stiffness=0.0,
                    damping=0.0,
                    feedforward_torque=0.0,
                    control_mode="MIT"
                )
                time.sleep(0.01)
            
            # Wait a moment for motors to settle
            print("Waiting for motors to settle...")
            time.sleep(1.0)
            
            # Run synchronization loop
            self.run_sync(update_rate_hz=update_rate_hz)
            
        except KeyboardInterrupt:
            print("\n\nSynchronization interrupted by user")
        except Exception as e:
            print(f"\nError during synchronization: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self.disconnect_mujoco()
            self.disconnect_hardware()
            print("\nDisconnected from hardware and MuJoCo")


def main():
    """Main function."""
    import argparse
    
    parser = argparse.ArgumentParser(description="Hardware-MuJoCo synchronization")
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
        "--scene",
        type=str,
        default=None,
        help="Path to MuJoCo scene XML (default: lecarm/scene.xml)"
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=100.0,
        help="Update rate in Hz (default: 100)"
    )
    
    args = parser.parse_args()
    
    sync = HardwareMuJoCoSync(
        can_interface=args.can_interface,
        motor_ids=args.motor_ids,
        feedback_ids=args.feedback_ids,
        bitrate=args.bitrate,
        scene_path=args.scene
    )
    
    sync.run(update_rate_hz=args.rate)


if __name__ == "__main__":
    main()

