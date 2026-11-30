"""chargelog2pnw: publish the traction battery's state to the /dev/shm mem-param `BattStatus`, ~1 Hz.

TELEMETRY ONLY. selfdrived's ces_events logger reads it once a minute in Park and at the start and end of
every drive, so the charging stops of both cars can be measured afterwards (owner 2026-11-30). Nothing
reads it for control.

Payload: {"ts": wall clock of the publish, <field>: value or None, ..., "why": {<field>: reason}}.
A field is None, with its reason in "why", when its frame was never received ("never"), is older than
FRESH_S on the parser's own clock ("stale<N>s"), or decodes outside the field's band ("range", e.g. a
Ford NoDataExists/Faulty sentinel). A stale number is never published as current (Rule 2). CANParser
pre-fills every signal with 0.0, so the value alone cannot say "never received"; ts_nanos can.

The messages must be registered with a nan frequency by the car's get_can_parsers (not alive-checked):
a telemetry signal that goes missing must never make the car undriveable. `cp.vl[...]` would register
a missing message ALIVE-CHECKED, so the receipt time is read from `cp.ts_nanos` first, which raises
KeyError instead (the everdrive2pnw rule).
"""
import time

from opendbc.car.carlog import carlog

PARAM_KEY = "BattStatus"
PUBLISH_S = 1.0     # the slowest source (Tesla BMS frames) is 1 Hz
FRESH_S = 5.0       # older than this on the parser clock -> None, "stale"
ERR_LOG_EVERY = 300

# Ford F-150 Lightning, bus 0. The same message and band everdrive_pnw.py uses for its socPct.
FORD_FIELDS = {
  "socPct": ("Battery_Traction_4_FD1", "BattTracSoc2_Pc_Actl", (0.0, 100.0), 2),
}

# Tesla Model S (Raven powertrain bus 4). Checked against rlogs 2026-11-30: the first 0x3D2 word stays flat
# in Park while the pack discharges at 4 kW and the second rises with it, so the first is CHARGE. 0x382
# remaining / full equals 0x302 SOCUI within 0.1 point (11-bit fields; 10-bit fields give remaining > full).
TESLA_FIELDS = {
  "socPct": ("BMS_socStatus", "BMS_socUI", (0.0, 100.0), 1),
  "chgKwh": ("BMS_kwhCounter", "BMS_kwhChargeTotal", (0.0, 4294967.295), 3),
  "dchgKwh": ("BMS_kwhCounter", "BMS_kwhDischargeTotal", (0.0, 4294967.295), 3),
  "remKwh": ("BMS_energyStatus", "BMS_nominalEnergyRemaining", (0.0, 200.0), 1),
  "fullKwh": ("BMS_energyStatus", "BMS_nominalFullPackEnergy", (0.1, 200.0), 1),
}


def decode(cp, fields: dict) -> tuple[dict, dict]:
  """(values, why) for one parser. A message the parser does not carry raises KeyError (caller logs it)."""
  out, why = {}, {}
  for name, (msg, sig, band, nd) in fields.items():
    ns = cp.ts_nanos[msg][sig]
    if ns == 0:
      out[name], why[name] = None, "never"
      continue
    age = (cp._last_update_nanos - ns) / 1e9
    if age > FRESH_S:
      out[name], why[name] = None, f"stale{age:.0f}s"
      continue
    v = cp.vl[msg][sig]
    if band[0] <= v <= band[1]:
      out[name] = round(v, nd)
    else:
      out[name], why[name] = None, "range"
  return out, why


class BattStatus:
  def __init__(self, fields: dict):
    self.fields = fields
    self._off = False
    self._next = 0.0
    self._params = None
    self._err = 0

  def update(self, cp) -> None:
    """Called from CarState.update() at 100 Hz. Never raises: an exception here would take down `card`."""
    if self._off:
      return
    now = time.monotonic()
    if now < self._next:
      return
    self._next = now + PUBLISH_S
    try:
      vals, why = decode(cp, self.fields)
    except KeyError as e:
      self._off = True   # the parser does not carry the message: that cannot change within a session
      carlog.warning("chargelog2pnw: %s is not registered on this parser; BattStatus is OFF for this session", e)
      return
    except Exception:
      self._log_err()
      return
    try:
      if self._params is None:
        from openpilot.common.params import Params
        self._params = Params("/dev/shm/params")
      self._params.put_nonblocking(PARAM_KEY, {"ts": round(time.time(), 2), **vals, "why": why})
    except Exception:
      self._log_err()

  def _log_err(self) -> None:
    self._err += 1
    if self._err == 1 or self._err % ERR_LOG_EVERY == 0:
      carlog.exception("chargelog2pnw: BattStatus publish failed (%d so far); it is stale or absent. The car is unaffected.", self._err)
