"""pathwrap2pnw: the angle-mode path angle through the real CarController, packer and parser. The wire has the negated value and its
signal ends at -0.5 rad: with a limit of 0.5235, +0.501 wrapped and went out as full lock to the other side."""
import importlib.util

import pytest

from opendbc.can import CANParser
from opendbc.car import DT_CTRL
from opendbc.car.ford.tests.test_engaged_smoke_pnw import FORD, _engaged_cc, _make_interface, _set_speed

pytestmark = pytest.mark.skipif(importlib.util.find_spec("cereal") is None, reason="cereal not on PYTHONPATH")

V = 7.  # m/s, the tight right turn of the recording. No deviation clip below 9 m/s
SAT = 0.447  # rad, just below the 90 % where the command may not grow any more: the last value before the recorded wrap


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("wanted", [0.1, 0.3, 0.44, 0.48, 0.499, 0.5, 0.501, 0.51, 0.5235, 0.53, 0.6])
def test_path_angle_on_the_wire_keeps_sign_and_size(sign, wanted):
  from opendbc.car.ford.lateral_angle_pnw import LateralAngleExt
  ci = _make_interface(FORD.FORD_F_150_LIGHTNING_MK1)
  ci.update([])
  _set_speed(ci, V)
  ci.CC._latext, ci.CC._latext_angle = None, LateralAngleExt(ci.CP)
  ci.CC._latext_angle.path_angle_blend_ratio = 0.  # no model here, the plan alone steers
  parser = CANParser("ford_lincoln_base_pt", [("LateralMotionControl2", 0)], 0)

  def drive(path_angle, seconds=1.):
    wire = []
    for _ in range(int(seconds / DT_CTRL)):
      now = int(ci.CC.frame * DT_CTRL * 1e9)
      gain = ci.CC._latext_angle.curvature_factor if ci.CC.frame > 5 else 1.
      for addr, dat, bus in ci.apply(_engaged_cc(path_angle / (V * gain)), now)[1]:
        if addr == 0x3d6:
          parser.update([(now + 1, [(addr, dat, bus)])])
          assert parser.vl["LateralMotionControl2"]["LatCtl_D2_Rq"] == 1
          wire.append(parser.vl["LateralMotionControl2"]["LatCtlPath_An_Actl"])
    assert ci.CC._latext_angle is not None, "fell back to the stock path"
    return wire

  wire = drive(sign * min(wanted, SAT)) + drive(sign * wanted)
  assert len(wire) == 40
  assert all(-sign * w >= 0. for w in wire), wire   # never the other side
  assert -sign * wire[-1] == pytest.approx(min(wanted, 0.5), abs=0.001)
