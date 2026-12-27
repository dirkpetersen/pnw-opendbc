"""port0113: every curvature that apply_ford_curvature_limits returns must pass the Ford safety. A blocked frame sets the
panda's last curvature to 0, so one frame over a limit is a steering interruption, not one late frame."""
import random

import pytest

from opendbc.car import structs
from opendbc.car.ford.fordlat_pnw import apply_ford_curvature_limits
from opendbc.car.ford.values import CAR, FordFlags, FordSafetyFlags
from opendbc.car.ford.values_pnw import BP_ANGLE_LIMITS, FORD_SAFETY_ANGLE_LIMITS
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

SEED_STEPS = 4000   # 200 s at 20 Hz


@pytest.mark.parametrize("limits", [FORD_SAFETY_ANGLE_LIMITS, BP_ANGLE_LIMITS], ids=["stock path", "4-signal path"])
@pytest.mark.parametrize("lag", [0, 1, 2])  # our yaw sample is this many frames of 100 Hz older than the newest one of the panda
@pytest.mark.parametrize("seed", range(4))
def test_the_panda_accepts_every_command(limits, seed, lag):
  rng = random.Random(seed)
  safety = libsafety_py.libsafety
  packer = CANPackerSafety("ford_lincoln_base_pt")
  CP = structs.CarParams(carFingerprint=CAR.FORD_F_150_LIGHTNING_MK1, flags=int(FordFlags.CANFD))
  safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD))
  safety.init_tests()

  t = 0
  v, target_v, measured, want, last = 5., 5., 0., 0., 0.
  samples = [0.] * 3
  sent = near_limit = 0
  for step in range(SEED_STEPS):
    if step % 200 == 0:
      target_v = rng.uniform(2, 38)
    if rng.random() < 0.04:   # a step of the plan, up to twice what the car can do at this speed
      want = rng.uniform(-1, 1) * min(0.02, 7 / v ** 2)
    if rng.random() < 0.01:   # the driver or the road takes the car away from the command
      measured += rng.uniform(-1, 1) * min(0.01, 3 / v ** 2)
    for _ in range(5):        # 100 Hz, one steering frame each 50 ms
      t += 10_000
      safety.set_timer(t)
      v += max(-0.04, min(0.04, target_v - v))
      measured += (last - measured) * 0.02 + rng.gauss(0, 1e-5)
      # Over ~3.6 m/s^2 upstream's own rules can contradict: the error band demands more curvature than its lateral accel limit
      # allows, when the speed rises in that moment. Not ours to change, and the driver holds the wheel there.
      measured = max(-3.4 / v ** 2, min(3.4 / v ** 2, measured))
      samples = [measured, *samples[:2]]
      v_can = round(v * 3.6, 2)
      for msg, values in (("BrakeSysFeatures", {"Veh_V_ActlBrk": v_can, "VehVActlBrk_D_Qf": 3}),
                          ("EngVehicleSpThrottle2", {"Veh_V_ActlEng": v_can, "VehVActlEng_D_Qf": 3}),
                          ("Yaw_Data_FD1", {"VehYaw_W_Actl": measured * v, "VehYawWActl_D_Qf": 3})):
        assert safety.safety_rx_hook(packer.make_can_msg_safety(msg, 0, values))
    if step == 0:
      safety.set_controls_allowed(True)   # the two speeds must agree before
    command = apply_ford_curvature_limits(want, last, samples[lag], v_can / 3.6, True, CP, limits)
    near_limit += command != want
    ok = safety.safety_tx_hook(packer.make_can_msg_safety("LateralMotionControl2", 0, {
      "LatCtl_D2_Rq": 1, "LatCtlPath_An_Actl": 0.0005, "LatCtlCurv_No_Actl": command,   # not a neutral frame, that relaxes the limits
      "LatCtlPathOffst_L_Actl": 0, "LatCtlCrv_NoRate2_Actl": 0}))
    assert ok, f"blocked at step {step}: {v=:.2f} {want=:.5f} {last=:.5f} {command=:.5f} {measured=:.5f}"
    last = command
    sent += 1
  assert sent == SEED_STEPS and near_limit > SEED_STEPS // 20, "positive control: the limits were in use"


@pytest.mark.parametrize("limits", [FORD_SAFETY_ANGLE_LIMITS, BP_ANGLE_LIMITS], ids=["stock path", "4-signal path"])
@pytest.mark.parametrize("v", [12., 20., 26., 35.])
def test_older_yaw_sample_at_the_edge_of_the_error_band(limits, v):
  """The measured curvature moves at up to the ISO jerk and we see it up to 50 ms late: the six samples of the panda still have ours"""
  safety = libsafety_py.libsafety
  packer = CANPackerSafety("ford_lincoln_base_pt")
  CP = structs.CarParams(carFingerprint=CAR.FORD_F_150_LIGHTNING_MK1, flags=int(FordFlags.CANFD))
  safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD))
  safety.init_tests()
  v_can = round(v * 3.6, 2)
  for _ in range(6):
    safety.safety_rx_hook(packer.make_can_msg_safety("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": v_can, "VehVActlBrk_D_Qf": 3}))
  safety.safety_rx_hook(packer.make_can_msg_safety("EngVehicleSpThrottle2", 0, {"Veh_V_ActlEng": v_can, "VehVActlEng_D_Qf": 3}))
  safety.set_controls_allowed(True)

  t, blocked = 0, []
  last_can = min(150, int(2.2 / v ** 2 * 50000))
  for sign in (-1, 1):
    for side in (-1, 1):  # the command is above or below the measured curvature
      for beyond in range(-12, 30):  # CAN units over the edge, in our sample
        for slope in (-1., -0.5, 0., 0.5, 1.):
          for lag in range(6):
            per_sample = slope * 3.5 / v ** 2 * 0.01
            ours = last_can / 50000 - side * (0.002 + beyond / 50000)
            for age in range(5, -1, -1):  # the newest is `lag` samples newer than ours
              safety.safety_rx_hook(packer.make_can_msg_safety("Yaw_Data_FD1", 0, {
                "VehYaw_W_Actl": sign * (ours + (lag - age) * per_sample) * v_can / 3.6, "VehYawWActl_D_Qf": 3}))
            safety.set_desired_curvature_last(sign * last_can)
            for want in (ours, 0.02 * side, -0.02 * side):
              t += 50_000
              safety.set_timer(t)
              command = apply_ford_curvature_limits(sign * want, sign * last_can / 50000, sign * ours, v_can / 3.6, True, CP, limits)
              if not safety.safety_tx_hook(packer.make_can_msg_safety("LateralMotionControl2", 0, {
                   "LatCtl_D2_Rq": 1, "LatCtlPath_An_Actl": 0.0005, "LatCtlCurv_No_Actl": command,
                   "LatCtlPathOffst_L_Actl": 0, "LatCtlCrv_NoRate2_Actl": 0})):
                blocked.append((sign, side, beyond, slope, lag, round(want, 4), round(command * 50000)))
              safety.set_desired_curvature_last(sign * last_can)
  assert not blocked, f"{len(blocked)} blocked: {blocked[:8]}"
