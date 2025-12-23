"""Unified robot arm interface with abstraction layer."""

from typing import List, Optional, Literal
import time

from .controller import RobotController
from .sim_controller import MuJoCoController
from .lecarm_hardware import LeCARMCANController


class RobotArm:
    """Unified interface for LeCARM robot arm control (simulation or hardware)."""
    
    def __init__(
        self,
        mode: Literal["sim", "hardware"] = "sim",
        can_interface: str = "can0",
        motor_ids: Optional[List[int]] = None,
        scene_path: Optional[str] = None,
        headless: bool = False
    ):
        """
        Initialize robot arm controller.
        
        Args:
            mode: 'sim' for simulation, 'hardware' for real hardware
            can_interface: CAN interface name (only used in hardware mode)
            motor_ids: List of motor CAN IDs (only used in hardware mode)
            scene_path: Path to MuJoCo scene XML (only used in sim mode)
            headless: Run simulation without GUI (only used in sim mode)
        """
        self.mode = mode
        
        if mode == "sim":
            self.controller: RobotController = MuJoCoController(
                scene_path=scene_path,
                headless=headless
            )
        elif mode == "hardware":
            self.controller = LeCARMCANController(
                can_interface=can_interface,
                motor_ids=motor_ids
            )
        else:
            raise ValueError(f"Invalid mode: {mode}. Must be 'sim' or 'hardware'")
    
    def connect(self) -> bool:
        """Connect to the robot (simulation or hardware)."""
        return self.controller.connect()
    
    def disconnect(self) -> None:
        """Disconnect from the robot."""
        self.controller.disconnect()
    
    def set_joint_positions(self, positions: List[float]) -> bool:
        """
        Set target positions for all joints.
        
        Args:
            positions: List of 6 joint positions in radians
        
        Returns:
            True if successful, False otherwise
        """
        return self.controller.set_joint_positions(positions)
    
    def get_joint_positions(self) -> Optional[List[float]]:
        """
        Get current joint positions.
        
        Returns:
            List of 6 joint positions in radians, or None if unavailable
        """
        return self.controller.get_joint_positions()
    
    def set_joint_velocities(self, velocities: List[float]) -> bool:
        """
        Set target velocities for all joints.
        
        Args:
            velocities: List of 6 joint velocities in rad/s
        
        Returns:
            True if successful, False otherwise
        """
        return self.controller.set_joint_velocities(velocities)
    
    def get_joint_velocities(self) -> Optional[List[float]]:
        """
        Get current joint velocities.
        
        Returns:
            List of 6 joint velocities in rad/s, or None if unavailable
        """
        return self.controller.get_joint_velocities()
    
    def is_connected(self) -> bool:
        """Check if robot is connected."""
        return self.controller.is_connected()
    
    def step(self) -> None:
        """
        Step simulation forward (only for simulation mode).
        Does nothing in hardware mode.
        """
        if self.mode == "sim" and isinstance(self.controller, MuJoCoController):
            self.controller.step()
    
    def move_to_home(self) -> bool:
        """
        Move robot to home position (all joints at 0).
        
        Returns:
            True if successful, False otherwise
        """
        home_position = [0.0] * 6
        return self.set_joint_positions(home_position)
    
    def enable_gravity_compensation(self, enable: bool = True) -> bool:
        """
        Enable or disable gravity compensation.
        
        Args:
            enable: True to enable, False to disable
        
        Returns:
            True if successful, False if not supported
        """
        if hasattr(self.controller, 'enable_gravity_compensation'):
            return self.controller.enable_gravity_compensation(enable)
        return False
    
    def get_gravity_compensation_torques(self) -> Optional[List[float]]:
        """
        Get gravity compensation torques for current configuration.
        
        Returns:
            List of gravity compensation torques, or None if not supported
        """
        if hasattr(self.controller, 'get_gravity_compensation_torques'):
            return self.controller.get_gravity_compensation_torques()
        return None
    
    def move_to_position(self, positions: List[float], duration: float = 2.0) -> bool:
        """
        Smoothly move to target positions over specified duration.
        
        Args:
            positions: Target joint positions in radians
            duration: Movement duration in seconds
        
        Returns:
            True if successful, False otherwise
        """
        if len(positions) != 6:
            print("Expected 6 joint positions")
            return False
        
        current = self.get_joint_positions()
        if current is None:
            return False
        
        start_time = time.time()
        while time.time() - start_time < duration:
            elapsed = time.time() - start_time
            t = elapsed / duration
            
            # Simple linear interpolation
            interpolated = [
                curr + (target - curr) * t
                for curr, target in zip(current, positions)
            ]
            
            self.set_joint_positions(interpolated)
            
            if self.mode == "sim":
                self.step()
            
            time.sleep(0.01)  # 100 Hz control loop
        
        # Ensure we reach the target
        self.set_joint_positions(positions)
        if self.mode == "sim":
            self.step()
        
        return True

