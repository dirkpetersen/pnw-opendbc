import re
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR
from opendbc.car.tesla.values import CANBUS, CAR, DBC

Ecu = CarParams.Ecu

# Fields prefixed unknown_* we observe structurally but don't know the meaning of.
# Only `platform` has evidence-backed semantic meaning (matches car_model in FW_VERSIONS).
#
# unknown_prefix is everything before the comma; we don't split it because we don't know what its
# parts mean, but observed shape is: <family>_<package>_<triplet> (<build>), e.g.
#   TeMYG4 _ Main     _ 0.0.0 (78)     or     TeM3 _ SP_XP002p2 _ 0.0.0 (23)
#   family   package    triplet build           family  package    triplet build
#
# After the comma, the version string decomposes into:
#   platform             : E/Y/X = car model (Model 3 / Y / X). The only field with known meaning.
#   variant_code         : differentiator WITHIN a platform — hardware/trim/calibration bits packed
#                          into <digit?><letters?><3-digit series>, e.g. '4HP015', '4003', 'L014',
#                          'PR003'. We don't fully know what the parts mean individually, but the
#                          whole string identifies a specific variant within the car model.
#   software_major/minor : numeric components after the first '.' — conventional release numbers.
#                          minor is optional (e.g. 'E4S014.27' has no minor).
#
# Suspected (not confirmed): for M3/MY, `TeM3_*` outer + no-leading-digit variant_code == HW3, and
# `TeMYG4_*` outer + leading-'4' variant_code == HW4 (the 'G4' in TeMYG4 likely denotes Gen 4).
#
# Example full parse of 'TeMYG4_Main_0.0.0 (78),E4HP015.05.0':
#   unknown_prefix='TeMYG4_Main_0.0.0 (78)'
#   platform=E  variant_code=4HP015  software_major=05  software_minor=0
FW_RE = re.compile(
  rb'^(?P<unknown_prefix>.+),' +
  rb'(?P<platform>[EYX])' +
  rb'(?P<variant_code>\d?[A-Z]*\d{3})' +
  rb'\.(?P<software_major>\d+)' +
  rb'(?:\.(?P<software_minor>\d+))?$'
)

PLATFORM_TO_CAR = {
  b'E': CAR.TESLA_MODEL_3,
  b'Y': CAR.TESLA_MODEL_Y,
  b'X': CAR.TESLA_MODEL_X,
}

MODERN_PLATFORMS = set(PLATFORM_TO_CAR.values())

RAW_FW = {
  b'\x01\x0113\x04\x00\x01\x00\x00\x00\t\x00\x00\x00\x01\x00\x00\xff\xff',
  b'\x01\x0113\x04\x00\x01\x00\x00\x01\x01\x00\x00\x00\x00\x00\x00\xff\xff',
}


class TestTeslaFingerprint(unittest.TestCase):
  def test_fw_platform_code(self):
    # Every EPS FW must parse and its platform letter must match the car it's filed under.
    for car_model, ecus in FW_VERSIONS.items():
      if car_model not in MODERN_PLATFORMS:
        continue
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        if fw in RAW_FW:
          continue
        m = FW_RE.match(fw)

        assert m is not None, f"Unparsable FW: {fw}"
        assert PLATFORM_TO_CAR[m['platform']] == car_model, f"Platform letter {m['platform']!r} != {car_model.value}: {fw}"

  def test_radar_detection(self):
    # Test radar availability detection for cars with radar DBC defined
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_no_radar_car(self):
    # Model X doesn't have radar DBC defined, should always be unavailable
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_X, fingerprint, [], False, False, False)
      assert CP.radarUnavailable  # Always unavailable since no radar DBC


class TestTeslaLegacyAutosteer(unittest.TestCase):
  def setUp(self):
    # CarState changes the bus numbers for each legacy platform
    for bus in ("powertrain", "chassis", "radar", "autopilot_powertrain"):
      self.addCleanup(setattr, CANBUS, bus, getattr(CANBUS, bus))

  def _update(self, car, lat_control_enable, frames=20, send_frames=20):
    CI = CarInterface(CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False))
    cp = CI.can_parsers[Bus.chassis]
    packer = CANPacker(DBC[car][Bus.chassis])
    CI.update([(0, [])])  # the first update adds the messages to the parsers
    for i in range(1, frames + 1):
      msgs = []
      if i <= send_frames:
        msgs.append(packer.make_can_msg("MCU_chassisControl", cp.bus, {"MCU_latControlEnable": lat_control_enable}))
      CS = CI.update([(int(i * 0.4e9), msgs)])  # approximately 2.5 Hz
    return CS, cp

  def test_hw3(self):
    for lat_control_enable, invalid in ((0, False), (1, True)):
      with self.subTest(lat_control_enable=lat_control_enable):
        CS, _ = self._update(CAR.TESLA_MODEL_S_HW3, lat_control_enable)
        assert CS.invalidLkasSetting == invalid

  def test_hw3_missing_message(self):
    # A missing message reads 0, thus the parser must monitor it for canValid
    for send_frames, valid in ((20, True), (0, False), (5, False)):
      with self.subTest(send_frames=send_frames):
        _, cp = self._update(CAR.TESLA_MODEL_S_HW3, 0, send_frames=send_frames)
        assert cp.message_states[0x218].valid(cp._last_update_nanos, False) == valid

  def test_other_legacy(self):
    for car in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_X_HW2):
      with self.subTest(car=car):
        CS, _ = self._update(car, 1)
        assert not CS.invalidLkasSetting
