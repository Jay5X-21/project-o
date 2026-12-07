"""
Child vs parent collision watcher logic (no ROS in here so it can be tested).

Picture the parent as a puck sitting on the ground: a circle of `parent_radius`
(props included) and `parent_height` tall. The child is a ball of `child_radius`.
The child is in danger when it is horizontally inside the keep-out ring around
the parent AND not high enough above the parent's top. The one exception is the
landing corridor: straight above the platform, close is the whole point.

Two ways to know where the parent is from the child's point of view:
  vision     the child's camera sees the platform markers: direct and best
  telemetry  both positions + the offset between the two PX4 frames, learned
             while docked or whenever vision sees the platform
Everything is x North, y East, z Up (meters). Velocities come in PX4 NED.
"""

import math
from dataclasses import dataclass


@dataclass
class Limits:
    parent_radius: float = 0.40      # parent center to prop tips
    child_radius: float = 0.12
    margin: float = 0.10             # extra room on top of both radii
    parent_height: float = 0.25      # ground to the top of the platform
    vertical_margin: float = 0.15    # gap needed between the child's bottom and the parent's top
    corridor_radius: float = 0.12    # docking: this close to the platform center is allowed
    lookahead: float = 0.5           # seconds ahead to check, using current velocities
    lookahead_steps: int = 5

    @property
    def keepout_radius(self):
        return self.parent_radius + self.child_radius + self.margin


@dataclass
class Check:
    danger: bool
    reason: str
    horizontal: float     # child to parent center, meters
    clearance: float      # child height above the parent's top, meters (can be negative)
    in_corridor: bool


def _danger_at(rel_h, clearance, limits):
    """rel_h: parent center minus child (N, E). clearance: child height above parent top."""
    d = math.hypot(rel_h[0], rel_h[1])
    in_corridor = d <= limits.corridor_radius
    if in_corridor:
        return False, d, in_corridor
    if d >= limits.keepout_radius:
        return False, d, in_corridor
    return clearance < limits.vertical_margin + limits.child_radius, d, in_corridor


def check(rel_h, clearance, rel_vel_h=(0.0, 0.0), climb_rate=0.0, limits=Limits()):
    """
    rel_h:      parent center minus child position, horizontal (N, E)
    clearance:  child height above the parent's top right now
    rel_vel_h:  how fast rel_h is changing (parent vel minus child vel, N, E)
    climb_rate: how fast the clearance is changing (child up speed minus parent up speed)
    """
    danger, d, in_corridor = _danger_at(rel_h, clearance, limits)
    if danger:
        return Check(True, f'too close: {d:.2f} m from the parent center, {clearance:+.2f} m vs its top',
                     d, clearance, in_corridor)

    # where will we be soon if nothing changes?
    for k in range(1, limits.lookahead_steps + 1):
        tau = limits.lookahead * k / limits.lookahead_steps
        future_h = (rel_h[0] + rel_vel_h[0] * tau, rel_h[1] + rel_vel_h[1] * tau)
        future_c = clearance + climb_rate * tau
        hit, fd, _ = _danger_at(future_h, future_c, limits)
        if hit:
            return Check(True, f'closing in: {fd:.2f} m from the parent center, '
                               f'{future_c:+.2f} m vs its top in {tau:.1f} s', d, clearance, in_corridor)
    return Check(False, 'clear', d, clearance, in_corridor)


class FrameOffset:
    """Where the parent's PX4 frame sits in the child's frame (horizontal only).

    Both PX4s share North/East from their compasses, so only a shift is needed.
    """

    def __init__(self):
        self.offset = None     # child-frame position of the parent-frame origin, (N, E)
        self.source = None

    def from_docked(self, child_pos, parent_pos):
        # docked: the child sits right on top of the parent center
        self.offset = (child_pos[0] - parent_pos[0], child_pos[1] - parent_pos[1])
        self.source = 'docked'

    def from_vision(self, child_pos, platform_rel, parent_pos, blend=0.2):
        # child + what the camera sees = parent center, in the child's frame
        measured = (child_pos[0] + platform_rel[0] - parent_pos[0],
                    child_pos[1] + platform_rel[1] - parent_pos[1])
        if self.offset is None:
            self.offset = measured
        else:
            self.offset = tuple(o + blend * (m - o) for o, m in zip(self.offset, measured))
        self.source = 'vision'

    def parent_in_child_frame(self, parent_pos):
        if self.offset is None:
            return None
        return (parent_pos[0] + self.offset[0], parent_pos[1] + self.offset[1])
