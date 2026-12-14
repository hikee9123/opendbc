"""Opt-in, metric classic-CAN stock SCC. No pedal engagement or standstill requests."""
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import Buttons, DBC, HyundaiFlags, HyundaiSafetyFlags

SafetyModel = structs.CarParams.SafetyModel
GAP_SHIFT = 11
STEP_NS = 600_000_000
SETTLE_NS = 1_200_000_000
MAX_PLAN_AGE_NS = 200_000_000
ACK_TIMEOUT_NS = 1_500_000_000


def configure_community(CP, gap):
  """Called after fingerprinting, before CarParams is published to pandad."""
  if (type(gap) is not int or not 1 <= gap <= 4 or CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or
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
  cfg.safetyParam = param | (gap << GAP_SHIFT) | (int(HyundaiSafetyFlags.COMMUNITY_LEGACY) if legacy else 0)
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
    self._pause("waiting")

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

  def update(self, CC, CS, now):
    car, request = CS.out, CC.cruiseControl
    cruise = car.cruiseState
    target = request.communityTargetKph
    gap = CS.CP.safetyConfigs[0].safetyParam >> GAP_SHIFT
    # Only a physical speed switch or a new SCC session clears a latched fault.
    if not cruise.enabled or any(b in (Buttons.SET_DECEL, Buttons.RES_ACCEL) for b in CS.cruise_buttons):
      self.reset()
      return None

    fresh = car.canValid and 0 < CS.community_rx_time <= now and now - CS.community_rx_time <= 100_000_000
    measured = cruise.speed * 3.6
    speed = round(measured) if fresh and CS.is_metric and 29.5 <= measured < 145.5 else 0
    if self.expected and not 0 <= now - self.sent_at < ACK_TIMEOUT_NS:
      self.fault = "timeout"
    elif speed and self.observed and speed != self.observed and not self.fault:
      if speed != self.expected:
        self.fault = "unexpected"
      else:
        self.observed = speed
        self.expected = self.direction = 0
    if self.fault:
      self.limit = self.expected = 0
      self._pause(self.fault)
      return None

    if (not CC.enabled or CC.longActive or request.cancel or request.resume or request.override or
        car.gearShifter != structs.CarState.GearShifter.drive or car.standstill or car.accFaulted or
        car.gasPressed or car.brakePressed or car.parkingBrake or car.stockAeb or car.stockFcw or
        not cruise.available or cruise.standstill or cruise.nonAdaptive or not CS.is_metric or
        not 1 <= gap <= 4 or CS.community_gap != gap or CS.community_acc_mode != 1 or CS.community_display != 0 or
        any(CS.cruise_buttons) or any(CS.main_buttons) or car.buttonEvents or
        not CS.community_moving or not 30 <= car.vEgo * 3.6 <= 145 or not speed):
      self.limit = 0
      self._pause("gap" if CS.community_gap != gap else "paused")
      return None

    if not 0 < request.communityPlanMonoTime <= now or now - request.communityPlanMonoTime > MAX_PLAN_AGE_NS:
      # Permit only a brief loss of plan freshness, with unchanged SCC feedback.
      if not 0 < request.communityPlanMonoTime <= now or now - request.communityPlanMonoTime > 500_000_000:
        self.limit = 0
      self._pause("stale")
      return None
    if not 30 <= target <= 145:
      self.limit = 0
      self._pause("paused")
      return None

    if not 0 < now - self.last_update <= 100_000_000 or not self.last_update:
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
    self.expected = speed + direction
    self.sent_at = now
    self.next_step = now + STEP_NS
    self.state = "restoring" if direction > 0 else "reducing"
    return Buttons.RES_ACCEL if direction > 0 else Buttons.SET_DECEL
