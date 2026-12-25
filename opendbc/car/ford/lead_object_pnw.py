"""
truckradar2pnw: Ford's own lead object (Steer_Assist_Data, 0x3D7) as one radar point.

Ford's camera sends it on the camera bus at 20 Hz and makes it with the truck's front radar: distance, side and closing
speed of one object. Read only. CP.radarUnavailable stays True on purpose: False would switch on openpilot longitudinal
without Alpha Long and hide that switch (interface.py). radard uses the point only for a lead that the camera also sees.
"""
from collections import deque

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC

MSG = "Steer_Assist_Data"
ADDR = 0x3D7
LOST_FRAMES = 20       # card runs at 100 Hz: 0.2 s, 4 messages (longest gap in 290 min of driving: 0.105 s)
MAX_DIST = 95.         # m, the signal ends at 102 m and the last metres gave a false brake in the replay
NEW_OBJECT_DIST = 5.   # m in one message
NEW_OBJECT_SPEED = 2.  # m/s in one message
OPENING_WINDOW = 0.5   # s


class LeadObjectRadar:
  def __init__(self, CP):
    # nan rate: not alive-checked, and this parser is not one of CarState's, so a missing message never touches canValid
    self.rcp = CANParser(DBC[CP.carFingerprint][Bus.pt], [(MSG, float("nan"))], CanBus(CP).camera)
    self.age = 0           # card frames since the last message
    self.lost = False
    self.track_id = 0
    self.point: structs.RadarData.RadarPoint | None = None
    self.dists: deque[tuple[float, float]] = deque()   # (s, m) of this object in the last OPENING_WINDOW

  def update(self, can_packets) -> structs.RadarDataT | None:
    self.age += 1
    if ADDR in self.rcp.update(can_packets):
      self.age = 0
      self._update_point(self.rcp.vl[MSG], self.rcp.ts_nanos[MSG]["CmbbObjDistLong_L_Actl"] * 1e-9)

    lost = self.age >= LOST_FRAMES
    if lost != self.lost:
      self.lost = lost
      if lost:
        self.point = None
        carlog.error("truckradar2pnw: Ford's lead object (0x3D7) is missing, the lead comes from the comma's camera")
      else:
        carlog.warning("truckradar2pnw: Ford's lead object (0x3D7) is back")

    # one report per message; without messages keep liveTracks at 20 Hz so that no process sees a dead service
    if self.age != 0 and (self.age < 10 or self.age % 5 != 0):
      return None
    ret = structs.RadarData()
    # lost = one point that is not measured. Not a radar error (no alert), and no fork field in upstream's schema. radard drops it.
    ret.points = [structs.RadarData.RadarPoint(measured=False)] if self.lost else [self.point] if self.point is not None else []
    return ret

  def _update_point(self, vl, t: float) -> None:
    d = vl["CmbbObjDistLong_L_Actl"]
    if vl["CmbbObjConfdnc_D_Stat"] == 0 or not 0. < d < MAX_DIST:
      self.point = None
      return

    if self.point is None or abs(d - self.point.dRel) > NEW_OBJECT_DIST:
      self._new_object()
    v = self._speed(vl, d, t)
    if len(self.dists) > 1 and abs(v - self.point.vRel) > NEW_OBJECT_SPEED:
      self._new_object()
      v = self._speed(vl, d, t)

    self.point.dRel = d
    self.point.yRel = vl["CmbbObjDistLat_L_Actl"]  # left is positive
    self.point.vRel = v

  def _new_object(self) -> None:
    self.point = structs.RadarData.RadarPoint()
    self.point.trackId = self.track_id
    self.point.aRel = float("nan")
    self.point.yvRel = float("nan")
    self.point.measured = True
    self.track_id += 1
    self.dists.clear()

  def _speed(self, vl, d: float, t: float) -> float:
    self.dists.append((t, d))
    while t - self.dists[0][0] > OPENING_WINDOW + 0.01:
      self.dists.popleft()
    v = vl["CmbbObjRelLong_V_Actl"]
    if v < -0.05:
      return v
    # Ford reports only closing speeds, 0 for the rest: take the change of the distance. A new object starts at 0.
    t0, d0 = self.dists[0]
    return (d - d0) / max(t - t0, OPENING_WINDOW)
