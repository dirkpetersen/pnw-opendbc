"""lanechgui2pnw: openpilot's lane change on the cluster's own lane-change display (CAN FD, 0x4D6 LaneChange_Disp).

Ported from BluePilotDev/opendbc e46b94c5 (#72, John Christman), opendbc/sunnypilot/car/ford/bluepilot/lane_change_ui.py.
That folder may fall under the sunnypilot custom licence (LICENSE.md there), not MIT, so its two notices are kept here:
"This software is licensed under a custom license requiring permission for use."
"This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use."

Decoded there from a stock BlueCruise F-150: LaneChgStat_D_Dsply is 4 ready, 5/6 left/right pending, 7/8 left/right
changing, then 0 for about 50 ms before ready.

With safety-param bit LANE_CHANGE_UI the panda blocks the camera's frame and openpilot is the only sender, so the
camera's frame is relayed: unchanged, or with openpilot's lane change while openpilot steers. Display only.
Not ported: the in-lane shift icon (#119), pnw has no lane nudge.
"""
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.values import CarControllerParams

# openpilot's desire_helper.LANE_CHANGE_SPEED_MIN. Its other gates (road edge, blind spot) are not known here, so
# "ready" means openpilot steers and is fast enough, not that a lane change is allowed.
LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS

# cereal log.LaneChangeState / log.LaneChangeDirection
PRE_LANE_CHANGE = 1
CHANGING_STATES = (2, 3)  # laneChangeStarting, laneChangeFinishing
LEFT, RIGHT = 1, 2

# LaneChgStat_D_Dsply
OFF = 0
READY = 4
PENDING = {LEFT: 5, RIGHT: 6}
CHANGING = {LEFT: 7, RIGHT: 8}
CLEAR_FRAMES = 5       # 100 Hz frames of 0 after a change, as stock
NO_STOCK_FRAMES = 1000  # 10 s without the camera's first frame: say so


def display_state(lc_state: int, lc_dir: int, available: bool) -> int:
  if lc_state == PRE_LANE_CHANGE and lc_dir in PENDING:
    return PENDING[lc_dir]
  if lc_state in CHANGING_STATES and lc_dir in CHANGING:
    return CHANGING[lc_dir]
  return READY if available else OFF


class LaneChangeUi:
  def __init__(self):
    self.last_state = OFF
    self.clear_frames = 0
    self.values_last = None
    self.no_stock = 0  # frames in a row without a fresh camera frame
    self.seen = False

  def clear(self, packer, CAN) -> list:
    """Forget everything; one OFF frame if the cluster still shows a state (the payload is the last one sent)."""
    last, self.values_last = self.values_last, None
    self.last_state = OFF
    self.clear_frames = 0
    if last is None or last["LaneChgStat_D_Dsply"] == OFF:
      return []
    return [packer.make_can_msg("LaneChange_Disp", CAN.main, {**last, "LaneChgStat_D_Dsply": OFF, "LaneChgStat2_D_Dsply": OFF})]

  def display(self, lc_state: int, lc_dir: int, v_ego: float) -> int:
    state = display_state(lc_state, lc_dir, v_ego >= LANE_CHANGE_SPEED_MIN)
    if self.last_state in CHANGING.values() and state in (READY, OFF):
      self.clear_frames = CLEAR_FRAMES
    self.last_state = state
    if self.clear_frames > 0:
      self.clear_frames -= 1
      return OFF
    return state

  def update(self, lat_active: bool, model, CS, packer, CAN, frame: int) -> list:
    """100 Hz. model: the modelV2 frame the lateral control uses, None without one (then the camera's frame is relayed)."""
    stock = CS.lane_change_disp_stock
    log_at = 1 if self.seen else NO_STOCK_FRAMES  # a gap (over carstate's age limit) at once, a camera that never sent after 10 s
    if stock is None:  # never invent the rest of the frame: clear the cluster, then send nothing
      self.no_stock += 1
      if self.no_stock == log_at:
        carlog.error(f"lanechgui2pnw: LaneChange_Disp (0x4D6) from the camera {'stopped' if self.seen else 'never came'}, " +
                     "the cluster gets no lane-change display")
      return self.clear(packer, CAN)
    if self.no_stock >= log_at:
      carlog.warning(f"lanechgui2pnw: LaneChange_Disp (0x4D6) is back after {self.no_stock / 100:.1f} s without display")
    self.no_stock = 0
    self.seen = True

    values = stock
    if lat_active and model is not None:
      state = self.display(model.meta.laneChangeState.raw, model.meta.laneChangeDirection.raw, CS.out.vEgo)
      values = {**stock, "LaneChgStat_D_Dsply": state, "LaneChgStat2_D_Dsply": state}
    else:
      self.last_state = OFF
      self.clear_frames = 0

    # 1 Hz and on change, as the camera sends it
    if (frame % CarControllerParams.LKAS_UI_STEP) == 0 or values != self.values_last:
      msg = packer.make_can_msg("LaneChange_Disp", CAN.main, values)
      self.values_last = values  # only once it is packed: clear() needs what the cluster really shows
      return [msg]
    return []
