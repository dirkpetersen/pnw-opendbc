"""ravensetspeed2pnw: the Raven's DAS_setSpeed follows v_ego + accel (commaai opendbc 901c1384, #3314).

The old 0 / V_CRUISE_MAX set speed jerked after a gas override above the set speed. Decoded through the real DBC.
"""
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.teslacan_legacy import TeslaCANRaven
from opendbc.car.tesla.values import CANBUS, CAR, DBC

DBCS = DBC[CAR.TESLA_MODEL_S_HW3]


def _set_speed(accel, v_ego, active):
  can = TeslaCANRaven({CANBUS.party: CANPacker(DBCS[Bus.party]), CANBUS.powertrain: CANPacker(DBCS[Bus.pt])})
  addr, dat, bus = can.create_longitudinal_command(4, accel, 0, v_ego, active, False)
  cp = CANParser(DBCS[Bus.pt], [("DAS_control", 0)], bus)
  cp.update([(0, [(addr, dat, bus)])])
  return cp.vl["DAS_control"]["DAS_setSpeed"]


@pytest.mark.parametrize("active", [True, False])
@pytest.mark.parametrize("accel,v_ego", [(1.0, 20.0), (-2.0, 20.0), (0.0, 30.0), (-3.0, 1.0)])
def test_set_speed_is_v_ego_plus_accel(accel, v_ego, active):
  assert _set_speed(accel, v_ego, active) == pytest.approx(max(v_ego + accel, 0) * CV.MS_TO_KPH, abs=0.1)


def test_set_speed_capped_at_400_kph():
  assert _set_speed(2.0, 120.0, True) == pytest.approx(400.0, abs=0.1)
