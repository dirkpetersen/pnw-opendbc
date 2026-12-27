"""bp71items2pnw: the five F-150 Lightning firmware strings from BluePilot (ford-op/opendbc 2abe9990,
sunnypilot/car/ford/fingerprints_ext.py). A truck reporting any of them must fingerprint as the Lightning (exact
and fuzzy), and the Tesla Raven's firmware match must not change.
"""
import pytest

from opendbc.car import fw_versions, gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.fingerprints import FW_VERSIONS as FORD_FW
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.structs import CarParams
from opendbc.car.tesla.fingerprints import FW_VERSIONS as TESLA_FW
from opendbc.car.tesla.values import CAR as TESLA

Ecu = CarParams.Ecu
LIGHTNING = FORD.FORD_F_150_LIGHTNING_MK1
NEW = [
  (Ecu.abs, 0x760, b'NL38-2D053-AF' + b'\x00' * 11),
  (Ecu.abs, 0x760, b'RL38-2D053-BC' + b'\x00' * 11),
  (Ecu.fwdRadar, 0x764, b'ML3T-14D049-AH' + b'\x00' * 10),
  (Ecu.eps, 0x730, b'NL38-14D003-AA' + b'\x00' * 10),
  (Ecu.eps, 0x730, b'NL38-14D003-AC' + b'\x00' * 10),
]


def _live(table, brand, override=None):
  """One CarFw per ECU of `table`, the first listed version, with `override` = (ecu, addr, version) swapped in."""
  fw = []
  for (ecu, addr, sub), versions in table.items():
    version = versions[0]
    if override is not None and (ecu, addr) == override[:2]:
      version = override[2]
    fw.append(CarParams.CarFw(ecu=ecu, fwVersion=version, brand=brand, address=addr, subAddress=sub or 0))
  return fw


@pytest.mark.parametrize("ecu,addr,version", NEW)
def test_new_lightning_fw_matches_lightning_only(ecu, addr, version):
  assert version in FORD_FW[LIGHTNING][(ecu, addr, None)]
  live = _live(FORD_FW[LIGHTNING], "ford", (ecu, addr, version))
  exact, matches = match_fw_to_car(live, "", allow_fuzzy=False, log=False)
  assert exact and matches == {LIGHTNING}
  _, fuzzy = match_fw_to_car(live, "", allow_exact=False, log=False)
  assert fuzzy <= {LIGHTNING}  # fuzzy may decline, but must never pick another Ford


def test_raven_fw_match_unchanged():
  live = _live(TESLA_FW[TESLA.TESLA_MODEL_S_HW3], "tesla")
  exact, matches = match_fw_to_car(live, "", allow_fuzzy=False, log=False)
  assert exact and matches == {TESLA.TESLA_MODEL_S_HW3}


@pytest.mark.parametrize("camera, dashcam", [
  ({0x3d8: 8}, False),               # the camera woke late, its steering and ACC messages did not come yet
  ({0x3d6: 8, 0x186: 8}, False),
  ({0x3d6: 16, 0x186: 8}, True),     # SecOC: 16 byte messages
  ({0x3d8: 8, 0x186: 16}, True),
])
def test_only_a_real_secoc_truck_is_a_dashcam(camera, dashcam):
  """fordsecoc2pnw"""
  fp = gen_empty_fingerprint()
  fp[2] = camera
  assert interfaces[LIGHTNING].get_params(LIGHTNING, fp, [], False, False, False).dashcamOnly is dashcam


def test_a_platform_without_firmware_versions_matches_no_car(monkeypatch):
  """An empty entry had nothing to exclude it, so it matched each car and made each match ambiguous (2026-07-10)"""
  monkeypatch.setitem(fw_versions.FW_VERSIONS, FORD.FORD_BRONCO_SPORT_MK1, {})
  assert match_fw_to_car(_live(FORD_FW[LIGHTNING], "ford"), "", allow_fuzzy=False, log=False) == (True, {LIGHTNING})
