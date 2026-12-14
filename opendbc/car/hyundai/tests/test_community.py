from collections import defaultdict

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.community import configure_community
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, Buttons, HyundaiSafetyFlags


@pytest.fixture
def vehicle():
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = CarInterface(cp)
  assert configure_community(cp, 4)
  assert cp.safetyConfigs[0].safetyParam == (4 << 11) | HyundaiSafetyFlags.HYBRID_GAS
  cs = ci.CS
  cs.is_metric = True
  cs.community_gap, cs.community_acc_mode = 4, 1
  cs.lkas11, cs.clu11 = defaultdict(int), defaultdict(int)
  cs.out = structs.CarState(canValid=True, gearShifter="drive", vEgo=80 / 3.6,
                           cruiseState={"enabled": True, "available": True, "speed": 80 / 3.6})
  cc = structs.CarControl(enabled=True, cruiseControl={"communityTargetKph": 65})
  return ci, cc


@pytest.mark.parametrize("gap", [0, 5, -1, True, "4", None])
def test_default_and_invalid_gap(gap):
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  assert not configure_community(cp, gap)
  assert cp.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.hyundai


@pytest.mark.parametrize("field", ["passive", "dashcamOnly", "openpilotLongitudinalControl", "pcmCruise"])
def test_exclusions(field):
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  setattr(cp, field, field != "pcmCruise")
  assert not configure_community(cp, 4)


def test_canfd_unchanged():
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_IONIQ_5)
  assert not configure_community(cp, 4)
  assert cp.safetyConfigs[-1].safetyModel == structs.CarParams.SafetyModel.hyundaiCanfd


def step(ci, cc, tick, age=0):
  now = 1_000_000_000 + tick * 10_000_000
  cc.cruiseControl.communityPlanMonoTime = now - age
  return ci.CC.community.update(cc, ci.CS, now)


def test_controller_and_packer(vehicle):
  ci, cc = vehicle
  sent = []
  for i in range(320):
    now = 1_000_000_000 + i * 10_000_000
    cc.cruiseControl.communityPlanMonoTime = now
    if i == 125:
      ci.CS.out.cruiseState.speed = 79 / 3.6
      cc.cruiseControl.communityTargetKph = 120
    if i == 190:
      ci.CS.out.cruiseState.speed = 80 / 3.6
    _, messages = ci.apply(cc.as_reader(), now)
    sent.extend((i, data[0] & 7) for addr, data, bus in messages if addr == 0x4F1)
  assert sent == [(120, Buttons.SET_DECEL), (180, Buttons.RES_ACCEL)]


def test_no_repeat_without_ack(vehicle):
  ci, cc = vehicle
  assert [b for i in range(500) if (b := step(ci, cc, i))] == [Buttons.SET_DECEL]


def test_target_reversal(vehicle):
  ci, cc = vehicle
  assert not any(step(ci, cc, i) for i in range(115))
  cc.cruiseControl.communityTargetKph = 120
  assert not any(step(ci, cc, i) for i in range(115, 350))


@pytest.mark.parametrize("event", ["gasPressed", "brakePressed", "standstill", "parkingBrake", "stockAeb", "stockFcw",
                                   "manual", "cancel", "main", "gap", "stale", "imperial", "disabled", "inactive", "invalid", "op_long"])
def test_interruption_drops_restore(vehicle, event):
  ci, cc = vehicle
  cs = ci.CS
  for i in range(121):
    result = step(ci, cc, i)
  assert result == Buttons.SET_DECEL
  cs.out.cruiseState.speed = 79 / 3.6
  cc.cruiseControl.communityTargetKph = 100
  for i in range(121, 180):
    assert step(ci, cc, i) is None
  if event == "manual":
    cs.cruise_buttons.append(Buttons.RES_ACCEL)
  elif event == "main":
    cs.main_buttons.append(1)
  elif event == "gap":
    cs.community_gap = 3
  elif event == "cancel":
    cc.cruiseControl.cancel = True
  elif event == "imperial":
    cs.is_metric = False
  elif event == "disabled":
    cc.enabled = False
  elif event == "inactive":
    cs.out.cruiseState.enabled = False
  elif event == "invalid":
    cs.out.canValid = False
  elif event == "op_long":
    cc.longActive = True
  elif event != "stale":
    setattr(cs.out, event, True)
  assert step(ci, cc, 180, 250_000_000 if event == "stale" else 0) is None
  assert ci.CC.community.ceiling == 0 and ci.CC.community.expected == 0
  assert not cc.cruiseControl.resume
