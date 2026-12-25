"""truckradar2pnw: Ford's lead object (0x3D7) -> one radar point, through the real RadarInterface and a real CAN frame."""
import pytest

from opendbc.can import CANPacker
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford import lead_object_pnw as M
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CAR, FordSafetyFlags
from opendbc.car.pnw_vehicle import PnwVehicle

LIGHTNING = CAR.FORD_F_150_LIGHTNING_MK1
PACKER = CANPacker("ford_lincoln_base_pt")


def params(car=LIGHTNING, alpha_long=True):
  return CarInterface.get_params(car, {i: {} for i in range(8)}, [], alpha_long, False, False)


class Truck:
  """card: the radar interface runs at 100 Hz, the message comes at 20 Hz."""
  def __init__(self, bus=2):
    self.ri, self.bus, self.frame, self.reports = RadarInterface(params()), bus, 0, []

  def step(self, dat=None):
    self.frame += 1
    ret = self.ri.update([(self.frame * 10_000_000, [(M.ADDR, dat, self.bus)] if dat is not None else [])])
    self.reports.append(ret)
    return ret

  def msg(self, d=40., v=-2., y=1., conf=1):
    dat = PACKER.make_can_msg(M.MSG, 2, {"CmbbObjDistLong_L_Actl": d, "CmbbObjRelLong_V_Actl": v, "CmbbObjDistLat_L_Actl": y,
                                         "CmbbObjConfdnc_D_Stat": conf})[1]
    ret = self.step(dat)
    for _ in range(4):
      assert self.step() is None   # one report per message
    return ret


def test_the_message_becomes_one_point():
  ret = Truck().msg(d=40., v=-2., y=1.)
  p, = ret.points
  assert (p.dRel, p.yRel, p.vRel, p.measured) == (pytest.approx(40.), pytest.approx(1.), pytest.approx(-2.), True)
  assert not any(ret.errors.to_dict().values()) and not ret.leadObjectLost


@pytest.mark.parametrize("kw", [{"conf": 0}, {"d": 96.}, {"d": 102.2}, {"d": 0.}])
def test_no_object_and_the_end_of_the_range_give_no_point(kw):
  t = Truck()
  assert t.msg().points
  ret = t.msg(**kw)
  assert len(ret.points) == 0 and not ret.leadObjectLost


def test_opening_speed_comes_from_the_distance():
  t = Truck()
  for i in range(30):
    ret = t.msg(d=30. + 0.1 * i, v=0.)     # 0.1 m per message = 2 m/s
    assert -0.01 <= ret.points[0].vRel <= 2.01   # a new object never starts too fast
  assert ret.points[0].vRel == pytest.approx(2., abs=0.05)
  assert t.msg(d=33., v=-0.5).points[0].vRel == pytest.approx(-0.5)   # closing: Ford's own value, at once


def test_a_zero_speed_with_a_shrinking_distance_still_closes():
  t = Truck()
  for i in range(30):
    ret = t.msg(d=30. - 0.1 * i, v=0.)
  assert ret.points[0].vRel == pytest.approx(-2., abs=0.05)


@pytest.mark.parametrize("jump", [{"d": 46.}, {"v": -5.}])
def test_another_object_gets_another_track_id(jump):
  t = Truck()
  a, b = t.msg().points[0].trackId, t.msg().points[0].trackId
  assert a == b
  c = t.msg(**jump).points[0]
  assert c.trackId != b and c.vRel == pytest.approx(jump.get("v", -2.))
  t.msg(conf=0)
  assert t.msg(**jump).points[0].trackId not in (a, c.trackId)


def test_a_lost_message_drops_the_point_logs_once_and_is_no_error(monkeypatch):
  errors, back = [], []
  monkeypatch.setattr(M.carlog, "error", errors.append)
  monkeypatch.setattr(M.carlog, "warning", back.append)
  t = Truck()
  t.msg()
  start = t.frame
  while not t.ri.lead_object.lost and t.frame < start + 100:
    t.step()
  assert t.frame - (start - 4) == M.LOST_FRAMES
  t.reports.clear()
  for _ in range(200):
    t.step()
  got = [r for r in t.reports if r is not None]
  assert len(got) == 40                        # liveTracks stays at 20 Hz
  assert all(r.leadObjectLost and len(r.points) == 0 and not any(r.errors.to_dict().values()) for r in got)
  assert len(errors) == 1 and back == []
  ret = t.msg()
  assert ret.points and not ret.leadObjectLost and len(back) == 1


def test_a_truck_that_never_sends_it_stays_driveable():
  t = Truck()
  for _ in range(300):
    t.step()
  got = [r for r in t.reports if r is not None]
  assert got[-1].leadObjectLost and not any(got[-1].errors.to_dict().values())
  assert t.ri.lead_object.rcp.can_valid


def test_the_same_id_on_the_main_bus_is_not_read():
  assert Truck(bus=0).msg() is None


def test_only_the_lightning_with_openpilot_longitudinal():
  for car in CAR:
    for alpha_long in (False, True):
      cp = params(car, alpha_long)
      want = car == LIGHTNING and alpha_long
      assert PnwVehicle(cp).truck_radar is want
      assert (RadarInterface(cp).lead_object is not None) is want
  raven = interfaces["TESLA_MODEL_S_HW3"].get_non_essential_params("TESLA_MODEL_S_HW3")
  assert raven.openpilotLongitudinalControl and not PnwVehicle(raven).truck_radar


@pytest.mark.parametrize("alpha_long", [False, True])
def test_the_radar_does_not_change_who_controls_the_speed(alpha_long):
  """The trap: radarUnavailable = False gives openpilot longitudinal without Alpha Long and hides the switch."""
  cp = params(alpha_long=alpha_long)
  assert cp.radarUnavailable and cp.alphaLongitudinalAvailable and cp.openpilotLongitudinalControl is alpha_long
  assert bool(cp.safetyConfigs[-1].safetyParam & FordSafetyFlags.LONG_CONTROL) is alpha_long


def test_stock_acc_keeps_the_empty_20_hz_report():
  ri = RadarInterface(params(alpha_long=False))
  got = [ri.update([]) for _ in range(100)]
  assert [i for i, r in enumerate(got) if r is not None] == list(range(4, 100, 5))
  assert all(len(r.points) == 0 and not r.leadObjectLost for r in got if r is not None)
