"""Opt-in, metric classic-CAN stock SCC. No pedal engagement or standstill requests."""
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import Buttons, DBC, HyundaiFlags, HyundaiSafetyFlags

SafetyModel = structs.CarParams.SafetyModel
GAP_SHIFT = 11
STEP_NS = 600_000_000
SETTLE_NS = 1_200_000_000
MAX_PLAN_AGE_NS = 200_000_000
MAX_SAMPLE_AGE_NS = 100_000_000
ACK_TIMEOUT_NS = 1_500_000_000
PROPOSAL_NS = 5_000_000_000
SET_HOLD_NS = 500_000_000
OVERRIDE_GRACE_NS = 500_000_000


def main_steering_enabled(CP):
  return (CP.brand == "hyundai" and CP.pcmCruise and not CP.openpilotLongitudinalControl and
          len(CP.safetyConfigs) == 1 and CP.safetyConfigs[0].safetyModel == SafetyModel.hyundaiCommunity and
          bool(CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.COMMUNITY_MAIN_STEERING))


def configure_community(CP, gap, *, main_steering=False, gap_resume=False):
  """Called after fingerprinting, before CarParams is published to pandad."""
  if (type(main_steering) is not bool or type(gap_resume) is not bool or (gap_resume and not main_steering) or
      type(gap) is not int or not (0 if main_steering else 1) <= gap <= 4 or
      CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or
      CP.openpilotLongitudinalControl or not CP.pcmCruise or len(CP.safetyConfigs) != 1 or
      CP.flags & (HyundaiFlags.CANFD | HyundaiFlags.FCEV) or DBC.get(CP.carFingerprint, {}).get(Bus.pt) != "hyundai_can_generated"):
    return False
  cfg = CP.safetyConfigs[0]
  if cfg.safetyModel not in (SafetyModel.hyundai, SafetyModel.hyundaiLegacy):
    return False
  legacy = cfg.safetyModel == SafetyModel.hyundaiLegacy
  param = cfg.safetyParam
  if param & ~0x24B or (param & 3) == 3 or (legacy and param & HyundaiSafetyFlags.CAMERA_SCC):
    return False
  if legacy:
    param |= int(HyundaiSafetyFlags.COMMUNITY_LEGACY)
  if main_steering:
    param |= int(HyundaiSafetyFlags.COMMUNITY_MAIN_STEERING)
  if gap_resume:
    param |= int(HyundaiSafetyFlags.COMMUNITY_GAP_RESUME)
  cfg.safetyParam = param | (gap << GAP_SHIFT)
  cfg.safetyModel = SafetyModel.hyundaiCommunity
  return True


class CommunityButtons:
  def __init__(self):
    self.reset()

  def reset(self):
    self.driver = 0  # measured driver setting, retained independently of restoration authority
    self.observed = 0
    self.expected = 0
    self.sent_at = 0
    self.limit = 0
    self.fault = ""
    self._clear_suggestion()
    self._pause("waiting")

  def _clear_suggestion(self):
    self.last_sample = 0
    self.was_accelerating = False
    self.release_candidate = 0
    self.suggested = 0
    self.suggested_at = 0
    self.confirm_at = 0

  def _pause(self, state):
    self.state = state
    self.target = self.ceiling = self.direction = 0
    self.last_update = self.next_step = self.since = 0

  def write_status(self, status, CS):
    status.state = self.state if CS.is_metric else "imperial"
    status.actualGap = int(CS.community_gap) if 1 <= CS.community_gap <= 4 else 0
    speed = CS.out.cruiseState.speed * 3.6
    status.actualKph = round(speed) if CS.out.canValid and CS.is_metric and 0 < speed < 255 else 0
    status.driverKph = self.driver
    status.targetKph = self.target
    status.pendingKph = self.expected
    status.suggestedKph = self.suggested

  def _track_suggestion(self, CS, now, speed, eligible, plan_valid):
    """Consume only a physical SET confirmation. Never send buttons from pedal input."""
    car = CS.out
    if not (car.gasPressed or self.was_accelerating or self.release_candidate):
      return False
    if (not eligible or not self.driver or self.fault or self.expected or CS.community_acc_mode not in (1, 2)
        or any(b not in (Buttons.NONE, Buttons.SET_DECEL) for b in CS.cruise_buttons)
        or any(e.type != structs.CarState.ButtonEvent.Type.decelCruise for e in car.buttonEvents)):
      self._clear_suggestion()
      return False

    if car.gasPressed:
      self._clear_suggestion()
      if not any(CS.cruise_buttons):
        self.was_accelerating = True
        self.last_sample = now
      return False

    if not 0 < now - self.last_sample <= MAX_SAMPLE_AGE_NS:
      self._clear_suggestion()
      return False
    self.last_sample = now

    # CLU11 carries the metric cluster speed in half-km/h steps. Snapshot it once
    # at release, before any speed loss or a delayed SCC override transition.
    cluster = CS.clu11.get("CF_Clu_Vanz", 0)
    if self.was_accelerating:
      if 30 <= cluster <= 145 and not any(CS.cruise_buttons):
        candidate = int(cluster // 5) * 5
        if candidate >= self.driver + 5:
          self.release_candidate, self.suggested_at = candidate, now
      self.was_accelerating = False
    if not self.release_candidate:
      return False

    # SCC12 can continue reporting driver override for a few samples after
    # the pedal edge. Do not offer or accept SET until normal control returns.
    ready = plan_valid and CS.community_acc_mode == 1
    if not self.suggested:
      if not 0 <= now - self.suggested_at < OVERRIDE_GRACE_NS or any(CS.cruise_buttons):
        self._clear_suggestion()
        return False
      if not ready:
        return False
      self.suggested = self.release_candidate
    elif not ready:
      self._clear_suggestion()
      return False

    pressed = any(e.pressed for e in car.buttonEvents)
    held = bool(CS.cruise_buttons and CS.cruise_buttons[-1] == Buttons.SET_DECEL)

    if not self.confirm_at:
      if not 0 <= now - self.suggested_at < PROPOSAL_NS or not self.suggested <= cluster <= 145:
        self._clear_suggestion()
      elif pressed and held:
        self.confirm_at = now
        self._pause("confirming")
        return True
      return False

    # Respect a long press or another tap as an ordinary stock adjustment.
    elapsed = now - self.confirm_at
    if pressed or (held and elapsed >= SET_HOLD_NS):
      self._clear_suggestion()
      return False
    if not 0 <= elapsed < ACK_TIMEOUT_NS:
      self._clear_suggestion()
      self.fault = "timeout"
      return False
    if any(CS.cruise_buttons) or speed == self.observed:
      return True

    # Stock SCC handles the real SET first. A lower reply must never trigger
    # an automatic increase. Existing acknowledged SET steps trim any excess.
    if speed >= self.suggested + 5:
      self._clear_suggestion()
      self.fault = "unexpected"
      return False
    self.driver = min(self.suggested, speed)
    self.observed = speed
    self.limit = self.driver
    self._clear_suggestion()
    return False

  def update(self, CC, CS, now):
    car, request = CS.out, CC.cruiseControl
    cruise = car.cruiseState
    target = request.communityTargetKph
    gap = (CS.CP.safetyConfigs[0].safetyParam >> GAP_SHIFT) & 7
    # Only a physical speed switch or a new SCC session clears a latched fault.
    if not cruise.enabled:
      self.reset()
      return None

    fresh = car.canValid and 0 < CS.community_rx_time <= now and now - CS.community_rx_time <= MAX_SAMPLE_AGE_NS
    measured = cruise.speed * 3.6
    speed = round(measured) if fresh and CS.is_metric and 29.5 <= measured < 145.5 else 0
    eligible = (CC.enabled and not CC.longActive and not request.cancel and not request.resume and not request.override and
                car.gearShifter == structs.CarState.GearShifter.drive and not car.standstill and not car.accFaulted and
                not car.brakePressed and not car.parkingBrake and not car.stockAeb and not car.stockFcw and
                cruise.available and not cruise.standstill and not cruise.nonAdaptive and
                1 <= gap <= 4 and CS.community_gap == gap and CS.community_display == 0 and not any(CS.main_buttons) and
                CS.community_moving and 30 <= car.vEgo * 3.6 <= 145 and speed > 0)
    plan_fresh = 0 < request.communityPlanMonoTime <= now and now - request.communityPlanMonoTime <= MAX_PLAN_AGE_NS
    if self._track_suggestion(CS, now, speed, eligible, plan_fresh and 30 <= target <= 145):
      return None
    if any(b in (Buttons.SET_DECEL, Buttons.RES_ACCEL) for b in CS.cruise_buttons):
      self.reset()
      return None

    if self.expected and not 0 <= now - self.sent_at < ACK_TIMEOUT_NS:
      self.fault = "timeout"
    elif speed and self.observed and speed != self.observed and not self.fault:
      if speed != self.expected:
        self.fault = "unexpected"
      else:
        self.observed = speed
        self.expected = self.direction = 0
    if self.fault:
      self._clear_suggestion()
      self.limit = self.expected = 0
      self._pause(self.fault)
      return None

    if not eligible or car.gasPressed or CS.community_acc_mode != 1 or any(CS.cruise_buttons) or car.buttonEvents:
      self.limit = 0
      self._pause("gap" if CS.community_gap != gap else "paused")
      return None

    if not plan_fresh:
      # Permit only a brief loss of plan freshness, with unchanged SCC feedback.
      if not 0 < request.communityPlanMonoTime <= now or now - request.communityPlanMonoTime > 500_000_000:
        self.limit = 0
      self._pause("stale")
      return None
    if not 30 <= target <= 145:
      self.limit = 0
      self._pause("paused")
      return None

    if not 0 < now - self.last_update <= MAX_SAMPLE_AGE_NS or not self.last_update:
      if self.last_update:
        self.limit = 0
      self.next_step = now + SETTLE_NS
      self.direction = 0
    self.last_update = now
    if not self.driver:
      self.driver = self.observed = speed
    if not self.limit:
      self.limit = min(speed, self.driver)
    self.ceiling = min(self.driver, self.limit)
    self.target = min(target, self.ceiling)
    if self.expected:
      self.state = "reducing" if self.expected < speed else "restoring"
      return None

    delta = self.target - speed
    direction = -1 if delta < 0 else 1 if delta > 0 else 0
    if direction != self.direction:
      self.direction, self.since = direction, now
    self.state = "settling" if now < self.next_step or direction else "holding"
    if not direction or now < self.next_step or now - self.since < (500_000_000 if direction > 0 else 200_000_000):
      return None
    self._clear_suggestion()
    self.expected = speed + direction
    self.sent_at = now
    self.next_step = now + STEP_NS
    self.state = "restoring" if direction > 0 else "reducing"
    return Buttons.RES_ACCEL if direction > 0 else Buttons.SET_DECEL
