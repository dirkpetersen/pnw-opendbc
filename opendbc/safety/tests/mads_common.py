"""mads2pnw -- shared assertions for the parallel lateral-authority flag.

The load-bearing claim these tests exist to hold down:

    controls_allowed_lateral is a PARALLEL authority added BESIDE the brake
    disengage, not a weakening of it. `controls_allowed` is still cleared on
    the rising edge of the brake pedal in EVERY configuration -- MADS off,
    MADS on/REMAIN_ACTIVE, MADS on/PAUSE, MADS on/DISENGAGE.

Mix into a car's safety test. The car test must provide:
  _mads_lateral_tx()   -- send one benign lateral command, return bool tx-allowed
  _mads_engage()       -- put the car in the normal engaged state
  _mads_brake(pressed) -- rx a brake-pedal message
  _mads_disengage_no_brake() -- rx a non-brake disengage (cruise cancel)
"""

import abc
import pathlib
import re

from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py


def _relatch_us_from_header() -> int:
  """Read MADS_BRAKE_RELATCH_US straight out of the C header.

  Hardcoding it here would let C and Python drift silently -- the window would still be tested,
  just not the one the panda actually runs."""
  hdr = pathlib.Path(__file__).resolve().parents[1] / "pnw" / "mads_declarations.h"
  for line in hdr.read_text().splitlines():
    if line.startswith("#define MADS_BRAKE_RELATCH_US"):
      return int(line.split()[2].rstrip("Uu"))
  raise AssertionError("MADS_BRAKE_RELATCH_US not found in mads_declarations.h")


MADS_BRAKE_RELATCH_US = _relatch_us_from_header()

# opendbc/safety/pnw/mads_declarations.h: MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH
MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH = 32


class MadsSteeringModeOnBrake:
  """Mirrors sunnypilot's MadsSteeringModeOnBrake (openpilot side: MadsLateralOnBrake toggle)."""
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


class MadsLateralOnBrakeTestBase(abc.ABC):
  @abc.abstractmethod
  def _mads_lateral_tx(self) -> bool:
    ...

  @abc.abstractmethod
  def _mads_engage(self) -> None:
    ...

  @abc.abstractmethod
  def _mads_brake(self, pressed: bool) -> None:
    ...

  @abc.abstractmethod
  def _mads_disengage_no_brake(self) -> None:
    """rx whatever makes this car drop controls_allowed WITHOUT the brake (cruise cancel)."""

  # --- helpers -------------------------------------------------------------

  def _mads_apply(self, enabled: bool, steering_mode: int = MadsSteeringModeOnBrake.REMAIN_ACTIVE) -> None:
    """Push the alternative_experience bits, then re-init the safety mode -- exactly the order
    real firmware sees (USB 0xdf, then USB 0xdc set-safety-mode)."""
    self.safety.set_mads_params(enabled,
                                steering_mode == MadsSteeringModeOnBrake.DISENGAGE,
                                steering_mode == MadsSteeringModeOnBrake.PAUSE)
    self._mads_reinit_safety_mode()

  def _mads_reinit_safety_mode(self) -> None:
    """Re-run set_safety_hooks with whatever mode/param this test class set up, so the mixin
    works for every subclass (including ones that override the safety param)."""
    self.safety.set_safety_hooks(self.safety.get_current_safety_mode(),
                                 self.safety.get_current_safety_param())

  # --- the core claim ------------------------------------------------------

  def test_mads_brake_always_clears_controls_allowed(self):
    """THE load-bearing claim. In every MADS configuration, including fully off, a brake press
    still clears controls_allowed. The brake check itself is never touched."""
    for enabled in (False, True):
      for mode in (MadsSteeringModeOnBrake.REMAIN_ACTIVE, MadsSteeringModeOnBrake.PAUSE,
                   MadsSteeringModeOnBrake.DISENGAGE):
        with self.subTest(mads_enabled=enabled, steering_mode=mode):
          self._mads_apply(enabled, mode)
          self._mads_engage()
          self.assertTrue(self.safety.get_controls_allowed())
          self._mads_brake(True)
          self.assertFalse(self.safety.get_controls_allowed(),
                           "brake press must always clear controls_allowed")

  def test_mads_off_is_todays_behaviour(self):
    """MADS off (the shipping default): a brake press blocks lateral, exactly as before."""
    self._mads_apply(False)
    self._mads_engage()
    self.assertTrue(self._mads_lateral_tx())
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx(), "MADS off: lateral must still die on brake")

  def test_mads_remain_active_lateral_survives_brake(self):
    """THE FEATURE: MADS on, REMAIN_ACTIVE -- brake takes longitudinal, leaves lateral."""
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._mads_lateral_tx(), "MADS REMAIN_ACTIVE: lateral must survive the brake")

  def test_mads_disengage_mode_kills_lateral_on_brake(self):
    self._mads_apply(True, MadsSteeringModeOnBrake.DISENGAGE)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_pause_mode_pauses_then_resumes(self):
    self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
    self._mads_engage()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._mads_lateral_tx())
    # releasing the brake restores lateral (brake was the only disengage reason)
    self._mads_brake(False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_pause_mode_held_brake_stays_paused(self):
    self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
    self._mads_engage()
    for _ in range(5):
      self._mads_brake(True)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._mads_brake(False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_pause_mode_release_needs_the_brake_as_only_reason(self):
    # a second reason while the brake is held
    self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
    self._mads_engage()
    self._mads_brake(True)
    self.safety.set_acc_main_on(False)
    self._mads_brake(True)
    self._mads_brake(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    # lateral was never on
    self._mads_reinit_safety_mode()
    self._mads_brake(True)
    self._mads_brake(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_pause_mode_disengage_drops_a_waiting_request(self):
    """Engaged with the brake held (standstill): the request waits for the release, another disengage ends it"""
    for main_off in (False, True):
      with self.subTest(main_off=main_off):
        self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
        self._mads_brake(True)
        self.safety.set_controls_allowed(True)
        self._mads_brake(True)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        if main_off:
          self.safety.set_acc_main_on(True)
          self.safety.set_acc_main_on(False)
        self._mads_brake(False)
        self.assertEqual(not main_off, self.safety.get_controls_allowed_lateral())

  def test_mads_disengage_mode_wins_over_pause_mode(self):
    exp = ALTERNATIVE_EXPERIENCE  # set_mads_params never sets both bits
    self.safety.set_alternative_experience(exp.ENABLE_MADS | exp.MADS_DISENGAGE_LATERAL_ON_BRAKE | exp.MADS_PAUSE_LATERAL_ON_BRAKE)
    self._mads_reinit_safety_mode()
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._mads_brake(True)
    self._mads_brake(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_cancel_drops_lateral(self):
    """pnw addition beyond upstream: openpilot losing controls for a NON-brake reason (a CANCEL
    press, a fault, anything) also ends lateral authority. Without this the panda would keep
    permitting lateral indefinitely while the driver believes openpilot is off -- upstream can
    leave the latch standing because it has an openpilot-side MADS state machine and the
    heartbeat_engaged_mads watchdog; this tree has neither."""
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._mads_disengage_no_brake()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "a non-brake disengage must take lateral authority with it")
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_acc_main_never_engages_lateral(self):
    """The only ENGAGE source is openpilot's own controls_allowed rising edge. ACC main coming on
    (the upstream engage source we dropped) must not arm lateral by itself."""
    self._mads_apply(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for _ in range(5):
      self.safety.set_acc_main_on(False)
      self.safety.set_acc_main_on(True)
      self._mads_brake(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  # --- the opt-in chain ----------------------------------------------------

  def test_mads_requires_the_alt_exp_bit(self):
    """Without ALT_EXP_ENABLE_MADS the state machine can never flip the global on, no matter how
    many engage edges it sees."""
    self.safety.set_alternative_experience(0)
    self._mads_reinit_safety_mode()
    self.assertFalse(self.safety.get_mads_system_enabled())
    for _ in range(5):
      self._mads_engage()
      self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_bits_are_independent_of_the_other_bits(self):
    """Each MADS bit works alone and next to any other alternative experience bit."""
    lat = ALTERNATIVE_EXPERIENCE
    for other in (0, 0xFFFF & ~(lat.ENABLE_MADS | lat.MADS_DISENGAGE_LATERAL_ON_BRAKE | lat.MADS_PAUSE_LATERAL_ON_BRAKE)):
      for mode_bit, after_brake, after_release in ((0, True, True), (lat.MADS_DISENGAGE_LATERAL_ON_BRAKE, False, False),
                                                   (lat.MADS_PAUSE_LATERAL_ON_BRAKE, False, True)):
        with self.subTest(other=other, mode_bit=mode_bit):
          self.safety.set_alternative_experience(other | lat.ENABLE_MADS | mode_bit)
          self._mads_reinit_safety_mode()
          self._mads_brake(False)
          self._mads_engage()
          self.assertTrue(self.safety.get_controls_allowed_lateral())
          self._mads_brake(True)
          self.assertEqual(after_brake, self.safety.get_controls_allowed_lateral())
          self._mads_brake(False)
          self.assertEqual(after_release, self.safety.get_controls_allowed_lateral())
      self.safety.set_alternative_experience(other)
      self._mads_reinit_safety_mode()
      self.assertFalse(self.safety.get_mads_system_enabled())

  def test_mads_bit_only_applied_at_safety_mode_init(self):
    """alternative_experience is latched into the MADS state machine by set_safety_hooks, not
    read live. This is why the openpilot toggle needs a reboot (documented in MADS2PNW.md)."""
    self._mads_apply(False)
    self.assertFalse(self.safety.get_mads_system_enabled())
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
    self.assertFalse(self.safety.get_mads_system_enabled(), "must not take effect until re-init")
    self._mads_reinit_safety_mode()
    self.assertTrue(self.safety.get_mads_system_enabled())

  def test_mads_lateral_cleared_on_safety_mode_change(self):
    """Any safety-mode change -- including the panda's drop to SILENT when the heartbeat is
    lost -- clears the latched lateral authority."""
    self._mads_apply(True)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._mads_reinit_safety_mode()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  # --- fault paths ---------------------------------------------------------

  def test_mads_lateral_cleared_on_lagging_rx(self):
    """safety_tick's lag detector drops lateral authority as well as controls_allowed."""
    self._mads_apply(True)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.set_timer(2_000_000)  # 2s, past every rx_check's lag threshold
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  # --- the lateral heartbeat watchdog (madsheartbeat2pnw) -------------------
  #
  # the panda calls safety_heartbeat_check() once a second. It is the exact mirror of the
  # existing `controls_allowed && !heartbeat_engaged` watchdog: if openpilot stops saying "I still
  # want lateral" (USB 0xf3 param2) while the latch is up, the panda revokes it after 3 ticks.
  #
  # THE CLAIM THESE TESTS HOLD DOWN: the watchdog can only ever REVOKE lateral, never grant it.

  def test_mads_heartbeat_watchdog_ends_a_waiting_request(self):
    """Carbon C4: engaged at a standstill with the brake held, openpilot goes away, then the driver releases the brake"""
    for ticks, granted in ((2, True), (3, False), (10, False)):
      self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
      self._rx(self._vehicle_moving_msg(0))
      self._mads_brake(True)
      self.safety.set_controls_allowed(True)
      self._mads_brake(True)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.safety.safety_heartbeat(True, False)
      for _ in range(ticks):
        self.safety.safety_heartbeat_check()
      self._mads_brake(False)
      self.assertEqual(granted, self.safety.get_controls_allowed_lateral(), ticks)

  def test_mads_heartbeat_watchdog_ends_a_pause(self):
    """Neon 3: engaged in pause mode, the brake is held, openpilot goes away, then the driver releases the brake. Also with a late brake"""
    for late in (False, True):
      for ticks, granted in ((2, True), (3, False), (10, False)):
        with self.subTest(late=late, ticks=ticks):
          self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
          self._mads_engage()
          if late:
            self._mads_disengage_no_brake()
          self._mads_brake(True)
          self.safety.safety_heartbeat(True, False)
          for _ in range(ticks):
            self.safety.safety_heartbeat_check()
          self.safety.safety_heartbeat(True, ticks == 10)  # too late
          self._mads_brake(False)
          self.assertEqual(granted, self.safety.get_controls_allowed_lateral())
          # the release starts no new count
          self.safety.safety_heartbeat(True, False)
          self.safety.safety_heartbeat_check()
          self.assertFalse(self.safety.get_controls_allowed_lateral())
          # a new engagement gives it back
          self.safety.safety_heartbeat(True, True)
          self._mads_disengage_no_brake()
          self._mads_engage()
          self.assertTrue(self.safety.get_controls_allowed_lateral())
          self.assertEqual(0, self.safety.get_heartbeat_engaged_mads_mismatches())

  def test_mads_pause_with_a_heartbeat_resumes(self):
    """The normal case: a long stop with the brake held, openpilot says that MADS is on"""
    self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
    self._mads_engage()
    self.safety.safety_heartbeat(True, True)
    self._mads_brake(True)
    for _ in range(60):
      self.safety.safety_heartbeat_check()
      self._mads_brake(True)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._mads_brake(False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_heartbeat_watchdog_counts_in_the_late_brake_window(self):
    """Carbon 3: the third tick between the drop of cruise and the brake. The brake gives nothing back then"""
    for ticks, granted in ((1, True), (2, False)):
      self._mads_apply(True)
      self._mads_engage()
      self.safety.safety_heartbeat(True, False)
      self.safety.safety_heartbeat_check()
      if ticks == 2:
        self.safety.safety_heartbeat_check()
      self._mads_disengage_no_brake()
      self.safety.safety_heartbeat_check()
      self._mads_brake(True)
      self.assertEqual(granted, self.safety.get_controls_allowed_lateral(), ticks)

  def test_mads_heartbeat_watchdog_revokes_after_three_ticks(self):
    """THE scenario the watchdog exists for: the driver braked, openpilot disengaged, MADS is
    holding lateral ALONE -- and then openpilot stops asking for it (selfdrived restarted,
    madsState went stale, MADS turned itself off) while pandad keeps the heartbeat alive. Three
    ticks later the panda takes the steering back. Note the brake press first: only in the
    lateral-only state is controls_allowed already down, so the tx gate
    (controls_allowed || controls_allowed_lateral) actually turns on this flag."""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._mads_lateral_tx())

    self.safety.safety_heartbeat(True, False)
    for tick in range(1, 3):
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed_lateral(), f"revoked too early at tick {tick}")
      self.assertEqual(tick, self.safety.get_heartbeat_engaged_mads_mismatches())
      self.assertTrue(self._mads_lateral_tx())

    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral(), "3rd tick must revoke")
    self.assertFalse(self._mads_lateral_tx(), "lateral tx must be blocked once the watchdog fires")
    self.assertEqual(MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH, self.safety.get_mads_disengage_reason())

  def test_mads_heartbeat_watchdog_resets_on_match(self):
    """Two bad ticks then a good one must clear the counter -- no accumulation across gaps."""
    self._mads_apply(True)
    self._mads_engage()
    self.safety.safety_heartbeat(True, False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertEqual(2, self.safety.get_heartbeat_engaged_mads_mismatches())

    self.safety.safety_heartbeat(True, True)
    self.safety.safety_heartbeat_check()
    self.assertEqual(0, self.safety.get_heartbeat_engaged_mads_mismatches())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # ... and it takes a full three again
    self.safety.safety_heartbeat(True, False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_heartbeat_watchdog_stays_engaged_while_openpilot_asks(self):
    """The watchdog must not be able to end a healthy lateral-only session. 100 s of openpilot
    saying "still steering" changes nothing."""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.safety.safety_heartbeat(True, True)
    for _ in range(100):
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self.assertEqual(0, self.safety.get_heartbeat_engaged_mads_mismatches())
    self.assertTrue(self._mads_lateral_tx())

  def test_mads_heartbeat_watchdog_can_never_grant_lateral(self):
    """THE fail-safe direction. With the latch DOWN, no combination of heartbeat value and tick
    count may ever raise controls_allowed_lateral -- MADS enabled or not."""
    for enabled in (False, True):
      for heartbeat in (False, True):
        with self.subTest(mads_enabled=enabled, heartbeat_engaged_mads=heartbeat):
          self._mads_apply(enabled)
          self.safety.set_controls_allowed_lateral(False)
          self.safety.safety_heartbeat(True, heartbeat)
          for _ in range(20):
            self.safety.safety_heartbeat_check()
            self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_heartbeat_watchdog_never_touches_longitudinal_authority(self):
    """The watchdog is lateral-only: it must not clear (or set) controls_allowed."""
    self._mads_apply(True)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat(True, False)
    for _ in range(20):
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed(),
                      "the LATERAL watchdog must never touch controls_allowed")

  def test_mads_heartbeat_watchdog_inert_with_mads_off(self):
    """With MADS off -- the shipping default, and every car but the opted-in Lightning -- the
    watchdog is a no-op: the latch can never be up, so nothing is ever revoked and behaviour is
    byte-for-byte what it was before madsheartbeat2pnw."""
    self._mads_apply(False)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat(True, False)
    for _ in range(200):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertEqual(0, self.safety.get_heartbeat_engaged_mads_mismatches())
    # and the pre-MADS lateral behaviour is untouched
    self.assertTrue(self._mads_lateral_tx())
    self._mads_brake(True)
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_heartbeat_default_is_revoke(self):
    """A panda that was never told "openpilot wants lateral" must revoke, never grant: the state starts
    zeroed. A `true` here would let an openpilot that does not send 0xf3 param2 satisfy the watchdog forever."""
    self.assertFalse(libsafety_py.ffi.new("SafetyCopy *").state.heartbeat_engaged_mads)
    safety_h = (pathlib.Path(__file__).parents[1] / "safety.h").read_text()
    for copy in ("safety_a", "safety_b"):
      self.assertEqual([" = {.setup = {.current_hooks = &nooutput_hooks}};"], re.findall(rf"(?m)^SafetyCopy {copy}(.*)$", safety_h))

  # --- the two copies of the state ------------------------------------------

  def _assert_copies_equal(self, step: str) -> None:
    lib = libsafety_py.libsafety
    a, b = (bytes(libsafety_py.ffi.buffer(libsafety_py.ffi.addressof(c))) for c in (lib.safety_a, lib.safety_b))
    self.assertEqual(a, b, f"copies differ after {step}")
    self.assertFalse(lib.safety_redundancy_fault, step)

  def test_mads_copies_equal_after_each_transition(self):
    """Every hook runs once per copy, so an edge that is seen by one copy only would show here."""
    for mode in (MadsSteeringModeOnBrake.REMAIN_ACTIVE, MadsSteeringModeOnBrake.PAUSE, MadsSteeringModeOnBrake.DISENGAGE):
      with self.subTest(mode=mode):
        self._mads_apply(True, mode)
        self._assert_copies_equal("mode init")
        lateral = []
        for step in (self._mads_engage, lambda: self._mads_brake(True), lambda: self._mads_brake(False), self._mads_lateral_tx,
                     self._mads_engage, self._mads_disengage_no_brake, lambda: self._mads_brake(True), lambda: self._mads_brake(False),
                     self._mads_engage, lambda: self.safety.set_acc_main_on(False), lambda: self.safety.set_acc_main_on(True),
                     self._mads_disengage_no_brake, self._mads_engage, lambda: self.safety.safety_heartbeat(True, False),
                     *[self.safety.safety_heartbeat_check] * 3):
          step()
          self._assert_copies_equal(f"step {len(lateral)}")
          lateral.append(self.safety.get_controls_allowed_lateral())
        self.assertIn(True, lateral)
        self.assertFalse(lateral[-1])
        self.assertGreaterEqual(sum(x != y for x, y in zip(lateral, lateral[1:], strict=False)), 5)

  def test_mads_mode_change_drops_lateral_in_both_copies(self):
    """The heartbeat value is the live signal of the host and stays, the authority does not."""
    self._mads_apply(True)
    self.safety.safety_heartbeat(True, True)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.set_safety_hooks(CarParams.SafetyModel.silent, 0)
    lib = libsafety_py.libsafety
    for copy in (lib.safety_a, lib.safety_b):
      self.assertFalse(copy.state.controls_allowed_lateral)
      self.assertFalse(copy.state.mads.system_enabled)
      self.assertTrue(copy.state.heartbeat_engaged_mads)
    self._assert_copies_equal("mode change")

  def test_mads_watchdog_drops_lateral_in_both_copies(self):
    self._mads_apply(True)
    self._mads_engage()
    self.safety.safety_heartbeat(True, False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    lib = libsafety_py.libsafety
    for copy in (lib.safety_a, lib.safety_b):
      self.assertFalse(copy.state.controls_allowed_lateral)
      self.assertTrue(copy.state.controls_allowed)
      self.assertEqual(MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH, copy.state.mads.current_disengage.active_reason)
    self._assert_copies_equal("watchdog")

  def test_mads_heartbeat_watchdog_counter_clears_on_the_latch_rising_edge(self):
    """Ticks counted against a previous latch must not carry over to a fresh one -- the exact
    mirror of safety.h clearing heartbeat_engaged_mismatches when controls_allowed rises."""
    self._mads_apply(True)
    self._mads_engage()
    self._mads_brake(True)
    self.safety.safety_heartbeat(True, False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertEqual(2, self.safety.get_heartbeat_engaged_mads_mismatches())

    # openpilot is asking again and re-engages -> fresh latch, fresh counter
    self.safety.safety_heartbeat(True, True)
    self._mads_brake(False)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertEqual(0, self.safety.get_heartbeat_engaged_mads_mismatches())

  # --- madsbrakerace2pnw: the late brake -----------------------------------

  def test_mads_late_brake_relatches_lateral(self):
    """THE REGRESSION, replayed at the safety layer.

    MEASURED ON THE TRUCK 2026-09-06: the driver braked with REMAIN_ACTIVE and everything
    disengaged. On the Ford both authorities read brake and cruise from the SAME 10 Hz message
    (EngBrakeData 0x165) and the PCM drops cruise on the pedal FASTER than BpedDrvAppl reports it,
    so `op_controls_allowed` falls while `braking` is still false -- the OP_DISENGAGE revoke fires
    before the brake exists, and the brake lands on the NEXT frame.

    A pure-Python mads_pnw test CANNOT see this: openpilot arming lateral while the panda has
    already revoked it is exactly the state that produces 2 s of blocked steering and then
    madsControlsMismatchLateral. Only a safety replay proves the two agree.
    """
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self._mads_disengage_no_brake()          # frame A: cruise drops, brake NOT yet reported
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "authority must still be revoked IMMEDIATELY -- the window only restores it")

    self._mads_brake(True)                   # frame B: the brake finally arrives
    self.assertTrue(self.safety.get_controls_allowed_lateral(),
                    "a brake inside MADS_BRAKE_RELATCH_US must restore lateral")
    self.assertTrue(self._mads_lateral_tx())

  def test_mads_late_brake_in_pause_mode_restores_at_the_release(self):
    self._mads_apply(True, MadsSteeringModeOnBrake.PAUSE)
    self._mads_engage()
    self._mads_disengage_no_brake()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._mads_brake(False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_cancel_without_brake_stays_off(self):
    """A CANCEL press with NO brake must never re-latch, however long we wait.

    This is the property openpilot CANNOT enforce on this car: carstate emits no ButtonType.cancel,
    so a cancel is indistinguishable from a brake-driven pcmDisable in Python. The panda can tell
    them apart because it reads the brake signal itself -- which is why the window lives here.
    """
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self._mads_disengage_no_brake()
    for _ in range(20):
      self._mads_brake(False)
      self.assertFalse(self.safety.get_controls_allowed_lateral(),
                       "no brake edge -> nothing may re-latch")
      self.assertFalse(self._mads_lateral_tx())

  def test_mads_late_brake_window_expires(self):
    """The window is BOUNDED. A brake long after the disengage is a NEW driver action and must not
    resurrect authority."""
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self._mads_disengage_no_brake()
    self.safety.set_timer(MADS_BRAKE_RELATCH_US + 1)   # past the bound
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "a brake after the window must not re-latch")
    self.assertFalse(self._mads_lateral_tx())

  def test_mads_late_brake_ignored_after_a_new_engagement(self):
    """The window of an old disengagement must not do anything once openpilot is engaged again."""
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self._mads_disengage_no_brake()
    self._mads_engage()
    self._mads_brake(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    # a request left over from that brake would latch lateral again after this
    self.safety.safety_heartbeat(True, False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._mads_brake(True)
    self._mads_brake(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_late_brake_never_relatches_in_disengage_mode(self):
    """With DISENGAGE selected (stock behaviour) the window must not exist at all."""
    self._mads_apply(True, MadsSteeringModeOnBrake.DISENGAGE)
    self._mads_engage()
    self._mads_disengage_no_brake()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_late_brake_needs_mads_enabled(self):
    """MADS off -> no window, no re-latch, on any car."""
    self._mads_apply(False)
    self._mads_engage()
    self._mads_disengage_no_brake()
    self._mads_brake(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_late_brake_refused_after_a_second_disengage(self):
    """A fault arriving INSIDE the window must kill the re-latch.

    mads_exit_controls() only updates `active_reason` `if (controls_allowed_lateral)`, and by the
    time this window is open the latch is already down -- so a second reason ORs into
    pending_reasons while active_reason still reads OP_DISENGAGE. Guarding on active_reason alone
    would re-latch lateral UNDER A LIVE FAULT and then erase the record of it.
    (Gemini review 2026-09-06.)
    """
    self._mads_apply(True, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self._mads_engage()
    self._mads_disengage_no_brake()          # window opens, pending = OP_DISENGAGE
    # a SECOND reason lands inside the window: ACC main goes off. The state machine runs on rx,
    # so drive it with a no-brake frame (which alone must never re-latch anything).
    self.safety.set_acc_main_on(False)
    self._mads_brake(False)
    self._mads_brake(True)                   # brake arrives while that fault stands
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "a fault inside the window must veto the late-brake re-latch")
    self.assertFalse(self._mads_lateral_tx())

class MadsBitsRefusedTestBase:
  """teslamads2pnw: every safety config EXCEPT the Ford and the Raven's internal HW3 panda (teslaLegacy
  FLAG_HW3 without FLAG_EXTERNAL_PANDA) must still REFUSE the MADS alternative_experience bits
  (set_safety_hooks, safety.h). Push the bits the way a buggy or
  compromised host would, then re-init: the state machine must stay off and lateral authority can never
  latch. Panda safety does not depend on openpilot's PnwVehicle gate being right.

  Needs from the car test: _pcm_status_msg(enable), _user_brake_msg(brake)."""

  def _mads_push_bits_and_reinit(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_safety_hooks(self.safety.get_current_safety_mode(), self.safety.get_current_safety_param())

  def test_mads_bits_refused(self):
    self._mads_push_bits_and_reinit()
    self.assertFalse(self.safety.get_mads_system_enabled())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for _ in range(5):
      self._rx(self._pcm_status_msg(False))
      self._rx(self._pcm_status_msg(True))
      self._rx(self._user_brake_msg(True))
      self._rx(self._user_brake_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_brake_still_takes_everything(self):
    """With the bits pushed anyway: the brake clears controls_allowed and no lateral latch exists."""
    self._mads_push_bits_and_reinit()
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_heartbeat_watchdog_cannot_affect_refused_config(self):
    """madsheartbeat2pnw: the 1 Hz lateral watchdog runs on EVERY config (panda main.c calls it
    unconditionally). Where the bits are refused the latch is always down, so it must never revoke,
    grant, or touch controls_allowed -- heartbeat flag in both states."""
    self._mads_push_bits_and_reinit()
    for heartbeat in (False, True):
      with self.subTest(heartbeat_engaged_mads=heartbeat):
        self._rx(self._pcm_status_msg(False))
        self._rx(self._pcm_status_msg(True))
        self.assertTrue(self.safety.get_controls_allowed())
        self.safety.safety_heartbeat(True, heartbeat)
        for _ in range(50):
          self.safety.safety_heartbeat_check()
        self.assertTrue(self.safety.get_controls_allowed(), "longitudinal authority untouched")
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._rx(self._user_brake_msg(True))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._user_brake_msg(False))
