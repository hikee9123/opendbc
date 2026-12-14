from collections import defaultdict

import pytest

from opendbc.can.parser import CANParser
from opendbc.car import structs
from opendbc.car.hyundai.community import configure_community
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, Buttons, HyundaiFlags, HyundaiSafetyFlags


@pytest.fixture
def vehicle():
  cp = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID)
  ci = CarInterface(cp)
  assert configure_community(cp, 4)
  assert cp.safetyConfigs[0].safetyParam == (4 << 11) | HyundaiSafetyFlags.HYBRID_GAS
  cs = ci.CS
  cs.is_metric = True
  cs.community_display = 0
  cs.community_moving = True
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
  ci.CS.community_rx_time = now
  cc.cruiseControl.communityPlanMonoTime = now - age
  return ci.CC.community.update(cc, ci.CS, now)


def test_controller_and_packer(vehicle):
  ci, cc = vehicle
  sent = []
  for i in range(320):
    now = 1_000_000_000 + i * 10_000_000
    ci.CS.community_rx_time = now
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


@pytest.mark.parametrize("display", [1, 2, 3, 4, 5, 6, 7])
def test_rejected_display_never_enters_pending(vehicle, display):
  ci, cc = vehicle
  ci.CS.community_display = display
  assert not any(step(ci, cc, i) for i in range(160))
  ci.CS.community_display = 0
  assert [i for i in range(160, 290) if step(ci, cc, i)] == [280]


@pytest.mark.parametrize("event", ["late", "jump", "gap_jump", "timeout"])
def test_untrusted_feedback_requires_driver(vehicle, event):
  ci, cc = vehicle
  ctrl = ci.CC.community
  for i in range(121):
    step(ci, cc, i)
  assert ctrl.expected == 79
  for i in range(121, 520):
    if event == "gap_jump":
      ci.CS.community_gap = 3 if i < 150 else 4
    if event in ("jump", "gap_jump") or (event == "late" and i >= 300):
      ci.CS.out.cruiseState.speed = (79 if event == "late" else 84) / 3.6
    assert step(ci, cc, i) is None
  assert ctrl.expected == 0 and ctrl.driver == 80
  assert ctrl.state == ("timeout" if event in ("late", "timeout") else "unexpected")
  ci.CS.cruise_buttons.append(Buttons.SET_DECEL)
  assert step(ci, cc, 520) is None
  ci.CS.cruise_buttons.clear()
  assert step(ci, cc, 521) is None
  assert ctrl.state == "settling"


@pytest.mark.parametrize("event", ["gap", "stale"])
def test_remember_driver_without_blind_restore(vehicle, event):
  ci, cc = vehicle
  for i in range(121):
    step(ci, cc, i)
  ci.CS.out.cruiseState.speed = 79 / 3.6
  cc.cruiseControl.communityTargetKph = 100
  step(ci, cc, 121)
  if event == "gap":
    ci.CS.cruise_buttons.append(Buttons.GAP_DIST)
    ci.CS.community_gap = 2
  assert step(ci, cc, 122, 250_000_000 if event == "stale" else 0) is None
  assert ci.CC.community.driver == 80
  ci.CS.cruise_buttons.clear()
  ci.CS.community_gap = 4
  sent = [i for i in range(123, 260) if step(ci, cc, i)]
  assert sent == ([] if event == "gap" else [243])


def test_stock_standstill_resume_path(vehicle):
  ci, cc = vehicle
  cs = ci.CS
  cs.out.standstill = cs.out.cruiseState.standstill = True
  cs.out.vEgo = 0
  cs.community_moving = False
  cs.community_display = 4
  cs.community_gap = 2
  cc.cruiseControl.resume = True
  cc.cruiseControl.communityTargetKph = 0
  sent = []
  for i in range(30):
    _, msgs = ci.apply(cc.as_reader(), 1_000_000_000 + i * 10_000_000)
    sent.extend(data[0] & 7 for addr, data, bus in msgs if addr == 0x4F1)
  assert sent == [Buttons.RES_ACCEL] * 225


def test_real_can_parser_and_main_only(vehicle):
  ci, cc = vehicle
  ci.update([])
  frames = [ci.CC.packer.make_can_msg(name, 0, values) for name, values in (
    ("SCC11", {"MainMode_ACC": 1, "TauGapSet": 4, "VSetDis": 80, "SCCInfoDisplay": 3}),
    ("SCC12", {"ACCMode": 0}), ("CLU11", {}), ("E_EMS11", {}), ("TCS13", {}), ("MDPS12", {}),
    ("WHL_SPD11", {"WHL_SPD_FL": 70, "WHL_SPD_RR": 29}))]
  now = 2_000_000_000
  state = ci.update([(now, frames)])
  assert state.cruiseState.available and not state.cruiseState.enabled
  assert ci.CS.community_rx_time == now and ci.CS.community_display == 3
  assert not ci.CS.community_moving
  cc.enabled = False
  _, msgs = ci.apply(cc.as_reader(), now)
  assert all(addr != 0x4F1 for addr, _, _ in msgs)


def test_community_telemetry(vehicle):
  ci, cc = vehicle
  for i in range(121):
    step(ci, cc, i)
  out = structs.car.CarOutput()
  ci.CC.community.write_status(out.community, ci.CS)
  assert out.community.state == "reducing"
  assert (out.community.driverKph, out.community.targetKph, out.community.pendingKph) == (80, 65, 79)
  assert out.community.actualGap == 4
  for i in range(121, 280):
    step(ci, cc, i)
  ci.CC.community.write_status(out.community, ci.CS)
  assert out.community.state == "timeout" and out.community.pendingKph == 0 and out.community.targetKph == 0


def test_gas_release_does_not_engage_or_resume(vehicle):
  ci, cc = vehicle
  ci.CS.out.cruiseState.enabled = False
  for i in range(350):
    ci.CS.out.gasPressed = i < 70
    now = 1_000_000_000 + i * 10_000_000
    ci.CS.community_rx_time = cc.cruiseControl.communityPlanMonoTime = now
    _, msgs = ci.apply(cc.as_reader(), now)
    assert all(addr != 0x4F1 for addr, _, _ in msgs)
    assert not cc.cruiseControl.resume
  assert ci.CC.community.driver == 0


@pytest.mark.parametrize("send_lfa", [True, False])
def test_stock_hda_with_main_off(vehicle, send_lfa):
  ci, cc = vehicle
  if send_lfa:
    ci.CP.flags |= HyundaiFlags.SEND_LFA.value
  ci.CS.out.cruiseState.enabled = ci.CS.out.cruiseState.available = cc.enabled = False
  cc.latActive = False
  _, msgs = ci.apply(cc.as_reader(), 1_000_000_000)
  assert not any(addr == 0x4F1 for addr, _, _ in msgs)
  lkas = [data for addr, data, _ in msgs if addr == 0x340]
  assert len(lkas) == 1
  parser = CANParser("hyundai_can_generated", [("LKAS11", 100), ("LFAHDA_MFC", 20)], 0)
  parser.update([(1_000_000_000, msgs)])
  assert parser.vl["LKAS11"]["CR_Lkas_StrToqReq"] == 0
  assert parser.vl["LKAS11"]["CF_Lkas_ActToi"] == 0
  assert any(addr == 0x485 for addr, _, _ in msgs) == send_lfa
  if send_lfa:
    assert parser.vl["LFAHDA_MFC"]["LFA_Icon_State"] == 0


def test_old_can_inputs_inhibit_requests(vehicle):
  ci, cc = vehicle
  for i in range(250):
    now = 1_000_000_000 + i * 10_000_000
    cc.cruiseControl.communityPlanMonoTime = now
    ci.CS.community_rx_time = now - 101_000_000
    assert ci.CC.community.update(cc, ci.CS, now) is None
  assert not ci.CC.community.expected
