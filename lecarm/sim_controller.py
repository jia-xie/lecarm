"""MuJoCo simulation controller for robot arm."""

from typing import List, Optional
import mujoco
import mujoco.viewer
import numpy as np
from pathlib import Path

from .controller import RobotController


class MuJoCoController(RobotController):
    """Controller for MuJoCo simulation."""
    
    def __init__(self, scene_path: Optional[str] = None, headless: bool = False):
        """
        Initialize MuJoCo controller.
        
        Args:
            scene_path: Path to MuJoCo scene XML file. If None, uses default.
            headless: If True, run without GUI
        """
        super().__init__(num_joints=6)
        self.scene_path = scene_path or str(Path(__file__).parent / "scene.xml")
        self.model = None
        self.data = None
        self.viewer = None
        self.headless = headless
        self._connected = False
        self._gravity_compensation_enabled = False
    
    def connect(self) -> bool:
        """Load MuJoCo model and initialize simulation."""
        try:
            self.model = mujoco.MjModel.from_xml_path(self.scene_path)
            self.data = mujoco.MjData(self.model)
            
            if not self.headless:
                self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
            
            self._connected = True
            return True
        except Exception as e:
            print(f"Failed to connect to MuJoCo: {e}")
            self._connected = False
            return False
    
    def disconnect(self) -> None:
        """Close MuJoCo simulation."""
        if self.viewer:
            self.viewer.close()
        self.viewer = None
        self.model = None
        self.data = None
        self._connected = False
    
    def set_joint_positions(self, positions: List[float]) -> bool:
        """Set target joint positions using position control."""
        if not self._connected or self.data is None:
            return False
        
        if len(positions) != self.num_joints:
            print(f"Expected {self.num_joints} positions, got {len(positions)}")
            return False
        
        # Set control targets (actuators are position-controlled)
        for i in range(min(len(positions), len(self.data.ctrl))):
            self.data.ctrl[i] = positions[i]
        
        # Apply gravity compensation if enabled
        if self._gravity_compensation_enabled:
            self._apply_gravity_compensation()
        
        return True
    
    def get_joint_positions(self) -> Optional[List[float]]:
        """Get current joint positions."""
        if not self._connected or self.data is None:
            return None
        
        return self.data.qpos[:self.num_joints].tolist()
    
    def set_joint_velocities(self, velocities: List[float]) -> bool:
        """Set target joint velocities."""
        if not self._connected or self.data is None:
            return False
        
        if len(velocities) != self.num_joints:
            print(f"Expected {self.num_joints} velocities, got {len(velocities)}")
            return False
        
        # Note: MuJoCo position actuators don't directly support velocity control
        # This would need velocity actuators in the XML
        print("Warning: Velocity control not directly supported with position actuators")
        return False
    
    def get_joint_velocities(self) -> Optional[List[float]]:
        """Get current joint velocities."""
        if not self._connected or self.data is None:
            return None
        
        return self.data.qvel[:self.num_joints].tolist()
    
    def is_connected(self) -> bool:
        """Check if MuJoCo is connected."""
        return self._connected
    
    def step(self) -> None:
        """Step the simulation forward."""
        if self._connected and self.model and self.data:
            # Apply gravity compensation before stepping if enabled
            if self._gravity_compensation_enabled:
                self._apply_gravity_compensation()
            else:
                # Clear gravity compensation when disabled
                self.data.qfrc_applied[:self.num_joints] = 0.0
            
            mujoco.mj_step(self.model, self.data)
            if self.viewer:
                self.viewer.sync()
    
    def render(self) -> None:
        """Render the current simulation state."""
        if self.viewer:
            self.viewer.sync()
    
    def get_gravity_compensation_torques(self) -> Optional[List[float]]:
        """
        Compute gravity compensation torques using MuJoCo inverse dynamics.
        
        Returns:
            List of gravity compensation torques for each joint
        """
        if not self._connected or self.model is None or self.data is None:
            return None
        
        # Set velocities and accelerations to zero to compute gravity-only torques
        qvel_prev = self.data.qvel.copy()
        qacc_prev = self.data.qacc.copy()
        
        self.data.qvel[:] = 0.0
        self.data.qacc[:] = 0.0
        
        # Compute inverse dynamics (torques needed to maintain current state with zero motion)
        mujoco.mj_forward(self.model, self.data)
        mujoco.mj_inverse(self.model, self.data)
        
        # Get the computed torques
        gravity_torques = self.data.qfrc_inverse[:self.num_joints].copy()
        
        # Restore previous velocities and accelerations
        self.data.qvel[:] = qvel_prev
        self.data.qacc[:] = qacc_prev
        
        return gravity_torques.tolist()
    
    def enable_gravity_compensation(self, enable: bool = True) -> bool:
        """
        Enable or disable gravity compensation.
        
        When enabled, gravity compensation torques are automatically applied
        when setting joint positions.
        
        Args:
            enable: True to enable, False to disable
        
        Returns:
            True if successful
        """
        self._gravity_compensation_enabled = enable
        return True
    
    def _apply_gravity_compensation(self) -> None:
        """Apply gravity compensation torques directly to joints."""
        if not self._connected or self.model is None or self.data is None:
            return
        
        gravity_torques = self.get_gravity_compensation_torques()
        if gravity_torques is None:
            return
        
        # Apply gravity compensation torques directly to joints using qfrc_applied
        # This counteracts gravity forces on the robot
        for i in range(min(len(gravity_torques), self.num_joints)):
            self.data.qfrc_applied[i] = -gravity_torques[i]  # Negative to counteract gravity

