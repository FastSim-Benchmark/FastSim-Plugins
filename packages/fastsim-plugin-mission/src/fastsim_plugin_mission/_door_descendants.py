"""Validate the rigid-to-door approximation for passive door attachments."""
import numpy as np
import pinocchio as pin
from fastsim.plugins import PluginContractError


class DoorDescendantGuard:
    def __init__(self, config):
        self.config = config
        self.references = {}

    def observe(self, name, door_pose, child_pose, door_twist, child_twist):
        if door_twist.frame_id != child_twist.frame_id:
            raise PluginContractError('door descendant twists use different frames')
        omega = np.asarray(door_twist.angular_rad_s)
        relative_v = (np.asarray(child_twist.linear_m_s)-np.asarray(door_twist.linear_m_s)
                      -np.cross(omega, child_pose.translation-door_pose.translation))
        relative_w = np.asarray(child_twist.angular_rad_s)-omega
        if (not np.isfinite(np.r_[relative_v, relative_w]).all()
                or np.linalg.norm(relative_v) > 1e-3 or np.linalg.norm(relative_w) > 1e-2):
            raise PluginContractError(f'door descendant moves independently of door: {name}')
        relative = door_pose.inverse()*child_pose
        reference = self.references.setdefault(name, relative.copy())
        delta = reference.inverse()*relative
        if (not np.isfinite(delta.homogeneous).all()
                or np.linalg.norm(delta.translation) > self.config.alignment_tolerance_m
                or np.linalg.norm(pin.log3(delta.rotation)) > self.config.alignment_tolerance_rad):
            raise PluginContractError(f'door descendant changed its relative pose: {name}')
