from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.tesla.values import DBC, CAR, CANBUS

RADAR_START_ADDR = 0x410
RADAR_MSG_COUNT = 80  # 40 points * 2 messages each

# Bosch radar is only on specific older vehicles and uses different CAN messages
BOSCH_RADAR_CARS = (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_X_HW2)
BOSCH_NUM_POINTS = 32
BOSCH_RADAR_POINT_FRQ = 8
BOSCH_TRIGGER_MSG = 878

# all that _update reads of the RadarPoint messages. The other signals stay 0.0 in rcp.vl
POINT_SIGNALS = ('Index', 'Index2', 'Tracked', 'LongDist', 'LatDist', 'LongSpeed', 'ProbExist')


def _is_bosch_radar(CP):
  return CP.carFingerprint in BOSCH_RADAR_CARS


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  is_bosch = _is_bosch_radar(CP)

  if is_bosch:
    messages = [('TeslaRadarSguInfo', 8)]
    num_points = BOSCH_NUM_POINTS
    freq = BOSCH_RADAR_POINT_FRQ
  else:
    messages = [('RadarStatus', 16)]
    num_points = RADAR_MSG_COUNT // 2
    freq = 16

  for i in range(num_points):
    messages.extend([
      (f'RadarPoint{i}_A', freq),
      (f'RadarPoint{i}_B', freq),
    ])

  parser = CANParser(DBC[CP.carFingerprint][Bus.radar], messages, CANBUS.radar)
  # the points are most of the CAN load of this parser. They have no counter and no checksum, so nothing else needs their other signals
  for state in parser.message_states.values():
    if state.name.startswith('RadarPoint'):
      state.signals = [s for s in state.signals if s.name in POINT_SIGNALS]
  return parser


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.bosch_radar = _is_bosch_radar(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)

    if self.bosch_radar:
      self.trigger_msg = BOSCH_TRIGGER_MSG
      self.num_points = BOSCH_NUM_POINTS
    else:
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
      self.num_points = RADAR_MSG_COUNT // 2

    self.last_radar_data: structs.RadarData | None = None

  def update(self, can_strings):
    ret = super().update(can_strings)

    # Bosch trigger is 8 Hz, below the 20 Hz liveTracks service freq, so repeat the last frame
    if self.rcp is not None and self.bosch_radar:
      if ret is None:
        return self.last_radar_data
      self.last_radar_data = ret

    return ret

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.bosch_radar:
      radar_status = rcp.vl['TeslaRadarSguInfo']
      if radar_status['RADC_HWFail']:
        ret.errors.radarFault = True
    else:
      radar_status = rcp.vl['RadarStatus']
      if radar_status['shortTermUnavailable']:
        ret.errors.radarUnavailableTemporary = True
      if radar_status['sensorBlocked'] or radar_status['vehDynamicsError']:
        ret.errors.radarFault = True

    for i in range(self.num_points):
      msg_a = rcp.vl[f'RadarPoint{i}_A']
      msg_b = rcp.vl[f'RadarPoint{i}_B']

      # Make sure msg A and B are together
      if msg_a['Index'] != msg_b['Index2']:
        continue

      if not msg_a['Tracked']:
        if i in self.pts:
          del self.pts[i]
        continue

      if self.bosch_radar and (msg_a['LongDist'] > 250.0 or msg_a['LongDist'] <= 0 or msg_a['ProbExist'] < 50.0):
        if i in self.pts:
          del self.pts[i]
        continue

      if i not in self.pts:
        self.pts[i] = structs.RadarData.RadarPoint()
        self.pts[i].trackId = self.track_id
        self.track_id += 1

      self.pts[i].dRel = msg_a['LongDist']
      self.pts[i].yRel = msg_a['LatDist']
      self.pts[i].vRel = msg_a['LongSpeed']

    ret.points = list(self.pts.values())
    return ret
