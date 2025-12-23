"""Base controller interface for robot arm control."""

from abc import ABC, abstractmethod
from typing import List, Optional
import numpy as np


class RobotController(ABC):
    """Abstract base class for robot arm controllers."""
    
    def __init__(self, num_joints: int = 6):
        """
        Initialize the controller.
        
        Args:
            num_joints: Number of joints in the robot arm (default: 6)
        """
        self.num_joints = num_joints
    
    @abstractmethod
    def connect(self) -> bool:
        """
        Connect to the robot controller.
        
        Returns:
            True if connection successful, False otherwise
        """
        pass
    
    @abstractmethod
    def disconnect(self) -> None:
        """Disconnect from the robot controller."""
        pass
    
    @abstractmethod
    def set_joint_positions(self, positions: List[float]) -> bool:
        """
        Set target positions for all joints.
        
        Args:
            positions: List of joint positions (radians for revolute joints)
        
        Returns:
            True if command sent successfully, False otherwise
        """
        pass
    
    @abstractmethod
    def get_joint_positions(self) -> Optional[List[float]]:
        """
        Get current joint positions.
        
        Returns:
            List of current joint positions (radians), or None if unavailable
        """
        pass
    
    @abstractmethod
    def set_joint_velocities(self, velocities: List[float]) -> bool:
        """
        Set target velocities for all joints.
        
        Args:
            velocities: List of joint velocities (rad/s)
        
        Returns:
            True if command sent successfully, False otherwise
        """
        pass
    
    @abstractmethod
    def get_joint_velocities(self) -> Optional[List[float]]:
        """
        Get current joint velocities.
        
        Returns:
            List of current joint velocities (rad/s), or None if unavailable
        """
        pass
    
    @abstractmethod
    def is_connected(self) -> bool:
        """
        Check if controller is connected.
        
        Returns:
            True if connected, False otherwise
        """
        pass
    
    def get_gravity_compensation_torques(self) -> Optional[List[float]]:
        """
        Compute gravity compensation torques for current joint configuration.
        
        This is an optional method - not all controllers may support it.
        
        Returns:
            List of gravity compensation torques, or None if not supported
        """
        return None
    
    def enable_gravity_compensation(self, enable: bool = True) -> bool:
        """
        Enable or disable gravity compensation.
        
        Args:
            enable: True to enable, False to disable
        
        Returns:
            True if successful, False if not supported
        """
        return False

