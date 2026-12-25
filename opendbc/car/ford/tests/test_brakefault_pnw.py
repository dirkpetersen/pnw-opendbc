"""brakefault2pnw: the brake module refusing (AccBrkDeny) or withdrawing (AccBrkDis) ACC braking is accFaulted with
openpilot longitudinal only (BluePilot opendbc PR #125 and #109).

The base frames are real Lightning frames (00000478--27d572842d seg 5, openpilot longitudinal, braking in Drive). The
fault bits were 0 in every log, so the tests set them in the real frame.
"""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR

BRK_213 = "ffff00040109f420"  # DesiredTorqBrk: AccBrkActv 1
ENG_165 = "10cd320000000000"  # EngBrakeData: CcStat 5 (active)
DENY, DIS, WARM = (5, 0x04), (5, 0x10), (7, 0x80)  # (byte, mask) in DesiredTorqBrk
ACTIVE, STANDBY, OFF = 5, 3, 0


def _acc_faulted(alpha_long, cc_stat, *bits):
  car_interface = interfaces[CAR.FORD_F_150_LIGHTNING_MK1]
  ci = car_interface(car_interface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, gen_empty_fingerprint(), [], alpha_long, False, False))
  assert ci.CP.openpilotLongitudinalControl is alpha_long
  brk, eng = bytearray.fromhex(BRK_213), bytearray.fromhex(ENG_165)
  for byte, mask in bits:
    assert not brk[byte] & mask
    brk[byte] |= mask
  eng[1] = eng[1] & ~7 | cc_stat
  ci.update([(0, [])])
  cs = ci.update([(10_000_000, [CanData(0x213, bytes(brk), 0), CanData(0x165, bytes(eng), 0)])])
  assert cs.cruiseState.enabled is (cc_stat == ACTIVE)
  return cs.accFaulted


@pytest.mark.parametrize("cc_stat,bits,expected", [
  (ACTIVE, (), False),         # the frame as recorded: normal braking
  (ACTIVE, (WARM,), False),    # the early warning: the module still brakes
  (ACTIVE, (DIS,), True),
  (ACTIVE, (DENY,), True),
  (STANDBY, (DENY,), True),    # refused: do not engage
  (STANDBY, (DIS,), False),    # also "not enabled" at start-up
  (OFF, (DIS,), False),
])
def test_brake_module_fault(cc_stat, bits, expected):
  assert _acc_faulted(True, cc_stat, *bits) is expected
  assert _acc_faulted(False, cc_stat, *bits) is False  # stock ACC: nothing changes
