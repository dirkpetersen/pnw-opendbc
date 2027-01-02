"""hwybrake2pnw: with openpilot longitudinal the Lightning brakes at every speed.

Until 2026-12-25 a BluePilot follow path decided above 50 mph. It set a brake request weaker than -0.75 to 0 and the
carcontroller started its 3.5 m/s^3 rate limit from that 0 each time, so without a lead no request ever got through.
These tests read the ACCDATA bytes of the real CarController.update and offer each one to the real panda safety.
"""
import importlib.util
from types import SimpleNamespace

import numpy as np
import pytest

import opendbc.car.ford.carcontroller as cc_mod
from opendbc.can import CANParser
from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR, FordSafetyFlags
from opendbc.car.pnw_vehicle import PnwVehicle
from opendbc.safety.tests.libsafety import libsafety_py

pytestmark = pytest.mark.skipif(importlib.util.find_spec("openpilot") is None, reason="openpilot not on PYTHONPATH, run from the pnw-pilot venv")

LIGHTNING = CAR.FORD_F_150_LIGHTNING_MK1
SPEEDS = [5., 10., 15., 20., 22.36, 25., 31., 38.]  # m/s; 45 and 50 mph are 20.1 and 22.35
REQUESTS = [-0.3, -0.5, -1., -2., -3.5]
STEP = 0.07 + 0.004  # 3.5 m/s^3 at 50 Hz + one CAN step
NO_LEAD = (0., 0., False)
LEADS = {  # time in s -> (dRel, vRel, status)
  "none": lambda t: NO_LEAD,
  "near": lambda t: (20., -2., True),
  "far closing": lambda t: (80., -8., True),
  "comes and goes": lambda t: (60., -5., True) if int(t / 0.3) % 2 else NO_LEAD,
}


class Truck:
  def __init__(self, monkeypatch, angle):
    class Veh(PnwVehicle):
      def __init__(self, CP):
        super().__init__(CP)
        self.angle_lat = angle
    monkeypatch.setattr(cc_mod, "PnwVehicle", Veh)
    CI = interfaces[LIGHTNING]
    self.ci = CI(CI.get_params(LIGHTNING, gen_empty_fingerprint(), [], True, False, False))
    assert self.ci.CP.openpilotLongitudinalControl
    self.ci.update([])
    self.ci.CC._read_motor_first = lambda: None  # brakelamp2pnw: not the param of the machine that runs the test
    assert (self.ci.CC._latext_angle is not None) == angle and (self.ci.CC._latext is not None) != angle  # no silent stock fallback
    self.lead, self.t, self.sent = LEADS["none"], 0., []
    if not angle:
      self._feed_lead(self.ci.CC._latext)
    self.parser = CANParser("ford_lincoln_base_pt", [("ACCDATA", 0)], 0)
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)

  def _feed_lead(self, ext):
    # The removed path read radarState from this SubMaster. Kept so that the test fails if a lead decides the braking here again.
    real = ext.update_sm

    def update_sm():
      real()
      d, v, status = self.lead(self.t)
      ext.sm.data["radarState"] = SimpleNamespace(leadOne=SimpleNamespace(status=status, dRel=d, vRel=v, vLead=self.ci.CS.out.vEgo + v))
      ext.sm.valid["radarState"] = True
    ext.update_sm = update_sm

  def run(self, request, speeds, pitch=0., a_ego=None):
    """One 100 Hz frame per speed; returns the ACCDATA sent. The truck does what is asked, unless a_ego is given."""
    cc = structs.CarControl(enabled=True, latActive=True, longActive=True, orientationNED=[0., pitch, 0.])
    cc.actuators.accel = float(request)
    cc.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
    cc = cc.as_reader()
    out = []
    for v in speeds:
      cs = self.ci.CS.out
      cs.vEgo = cs.vEgoRaw = float(v)
      cs.aEgo = float(request if a_ego is None else a_ego)
      cs.standstill, cs.canValid = False, True
      _, msgs = self.ci.apply(cc, int(self.t * 1e9))
      self.t += DT_CTRL
      for m in msgs:
        if m[0] == 0x186:
          assert self.safety.safety_tx_hook(libsafety_py.make_CANPacket(m[0], m[2], m[1])), "panda blocks ACCDATA"
          self.parser.update([(int(self.t * 1e9), [m])])
          x = self.parser.vl["ACCDATA"]
          out.append(SimpleNamespace(accel=x["AccBrkTot_A_Rq"], gas=x["AccPrpl_A_Rq"], brake=x["AccBrkDecel_B_Rq"],
                                     precharge=x["AccBrkPrchg_B_Rq"], stop=x["AccStopStat_B_Rq"], v_trg=x["AccVeh_V_Trg"]))
    assert len(out) >= len(speeds) // 2
    return out


@pytest.fixture(params=[False, True], ids=["curvature steering", "angle steering"])
def truck(request, monkeypatch):
  return Truck(monkeypatch, request.param)


@pytest.mark.parametrize("lead", LEADS)
@pytest.mark.parametrize("request_accel", REQUESTS)
def test_brake_request_is_sent(truck, lead, request_accel):
  for v in SPEEDS:
    truck.lead = LEADS["none"]
    last = truck.run(0., [v] * 40)[-1].accel
    assert last == pytest.approx(0., abs=0.004)
    truck.lead = LEADS[lead]
    for i, m in enumerate(truck.run(request_accel, [v] * 150)):
      where = f"{v} m/s, step {i}"
      assert m.accel == pytest.approx(max(request_accel, -0.07 * (i + 1)), abs=0.004), where
      assert last - m.accel <= STEP, where
      assert m.brake == 1 and m.precharge == 1 and m.stop == 0, where
      # the motor request is openpilot's own at once (+ at most 0.15 regen bias, never above 0), or off below -0.5
      assert (request_accel - 0.01 <= m.gas <= min(0., request_accel + 0.16)) if request_accel >= -0.5 else m.gas == -5., where
      last = m.accel


@pytest.mark.parametrize("lead", LEADS)
@pytest.mark.parametrize("request_accel", REQUESTS)
def test_no_step_through_45_and_50_mph(truck, lead, request_accel):
  truck.run(0., [26.] * 40)
  truck.lead = LEADS[lead]
  truck.run(request_accel, [26.] * 120)
  down = np.linspace(26., 17., 300)
  sent = truck.run(request_accel, np.concatenate([down, down[::-1], down]))
  assert all(m.accel == pytest.approx(request_accel, abs=0.004) for m in sent)
  assert {(m.brake, m.precharge, m.v_trg) for m in sent} == {(1, 1, sent[0].v_trg)}
  assert np.ptp([m.gas for m in sent]) == 0.


def test_brake_bit_hysteresis_at_highway_speed(truck):
  """On below 0.0 and off above +0.3, as below 45 mph."""
  assert truck.run(0.2, [31.] * 40)[-1].brake == 0
  assert truck.run(-0.1, [31.] * 40)[-1].brake == 1
  assert truck.run(0.2, [31.] * 40)[-1].brake == 1
  assert truck.run(0.4, [31.] * 40)[-1].brake == 0
