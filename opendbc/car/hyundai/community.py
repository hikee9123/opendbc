"""Opt-in, metric classic-CAN stock SCC. No pedal engagement or standstill requests."""
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import Buttons, DBC, HyundaiFlags, HyundaiSafetyFlags

SafetyModel = structs.CarParams.SafetyModel
GAP_SHIFT = 11
STEP_NS = 600_000_000
SETTLE_NS = 1_200_000_000
MAX_PLAN_AGE_NS = 200_000_000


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
    self.last_update = 0
    self.next_step = 0
    self.ceiling = 0
    self.observed = 0
    self.expected = 0
    self.direction = 0
    self.since = 0

  def update(self, CC, CS, now):
    car, request = CS.out, CC.cruiseControl
    cruise = car.cruiseState
    target = request.communityTargetKph
    gap = CS.CP.safetyConfigs[0].safetyParam >> GAP_SHIFT
    if (not CC.enabled or CC.longActive or request.cancel or request.resume or request.override or
        not car.canValid or car.gearShifter != structs.CarState.GearShifter.drive or car.standstill or
        car.gasPressed or car.brakePressed or car.parkingBrake or car.stockAeb or car.stockFcw or
        not cruise.enabled or not cruise.available or cruise.standstill or cruise.nonAdaptive or
        not CS.is_metric or not 1 <= gap <= 4 or CS.community_gap != gap or CS.community_acc_mode != 1 or
        any(CS.cruise_buttons) or any(CS.main_buttons) or car.buttonEvents or
        not 30 <= car.vEgo * 3.6 <= 145 or not 29.5 <= cruise.speed * 3.6 <= 145.5 or not 30 <= target <= 145 or
        not 0 < request.communityPlanMonoTime <= now or now - request.communityPlanMonoTime > MAX_PLAN_AGE_NS):
      self.reset()
      return None

    speed = round(cruise.speed * 3.6)
    if not 0 < now - self.last_update <= 100_000_000:
      self.reset()
    self.last_update = now
    if speed != self.observed:
      if speed != self.expected:
        # Driver or SCC changed speed independently. Discard any previous restoration authority.
        self.ceiling = speed
        self.next_step = now + SETTLE_NS
      self.observed = speed
      self.expected = self.direction = 0
    if self.expected:
      # A dropped command must never become a train of repeated button presses.
      return None

    delta = min(target, self.ceiling) - speed
    direction = -1 if delta < 0 else 1 if delta > 0 else 0
    if direction != self.direction:
      self.direction, self.since = direction, now
    if not direction or now < self.next_step or now - self.since < (500_000_000 if direction > 0 else 200_000_000):
      return None
    self.expected = speed + direction
    self.next_step = now + STEP_NS
    return Buttons.RES_ACCEL if direction > 0 else Buttons.SET_DECEL
