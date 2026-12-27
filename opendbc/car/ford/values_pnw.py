"""
fordsafety2pnw — Ford lateral control constants, ported from BluePilot (alan-polk),
bluepilotdev/bp-dev opendbc_repo/opendbc/sunnypilot/car/ford/values_ext.py.

Only the lateral-control constants are ported (BUTTONS / device-mount helpers in the BP source
belong to BP features not present in this tree).
"""

from opendbc.car.lateral import AngleSteeringLimits

# BluePilot: Max curvature for steering command (m^-1), from DBC file limits
CURVATURE_MAX = 0.02

# BluePilot: Curvature rate limits — 3-point breakpoints for smoother lateral control.
# Upstream opendbc uses 2-point ([5, 25]) with more conservative values.
# These allow higher rates at low speed for responsiveness, lower rates at mid-speed
# for comfort, and very low rates at highway speed for stability.
#
# Control (Python) uses stricter windup than unwind so OP stays inside panda when apply_std
# picks the wrong table. Safety firmware uses the "down" table for both, on top of its jerk limit:
# see FORD_CURVATURE_RATE_LOOKUP in opendbc/safety/modes/ford.h.
_BP_ANGLE_RATE_UP = ([5, 16, 25], [0.0025, 0.0012, 0.00008])
_BP_ANGLE_RATE_DOWN = ([5, 16, 25], [0.0025, 0.0014, 0.00018])
BP_ANGLE_LIMITS = AngleSteeringLimits(
  0.02,  # Max curvature for steering command, m^-1
  _BP_ANGLE_RATE_UP,
  _BP_ANGLE_RATE_DOWN,
)
# FORD_CURVATURE_RATE_LOOKUP of ford.h, for the paths without a table of their own
FORD_SAFETY_ANGLE_LIMITS = AngleSteeringLimits(CURVATURE_MAX, _BP_ANGLE_RATE_DOWN, _BP_ANGLE_RATE_DOWN)
