from collections import defaultdict

import pytest

from opendbc.can.parser import CANParser
from opendbc.car import create_button_events, structs
from opendbc.car.hyundai.carstate import BUTTONS_DICT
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


def accelerator_step(ci, cc, tick, cluster, *, gas=False, button=Buttons.NONE, speed=80, mode=None, age=0):
  cs = ci.CS
  cs.out.gasPressed = gas
  cs.community_acc_mode = mode if mode is not None else (2 if gas else 1)
  cs.clu11["CF_Clu_Vanz"] = cluster
  cs.out.vEgo = 25.
  cs.out.cruiseState.speed = speed / 3.6
  cs.out.buttonEvents = create_button_events(button, cs.cruise_buttons[-1], BUTTONS_DICT)
  cs.cruise_buttons.append(button)
  cc.cruiseControl.communityTargetKph = min(speed + 1, 145)
  return step(ci, cc, tick, age)


def accelerate(ci, cc, cluster=88, initial=80):
  for i in range(150):
    assert accelerator_step(ci, cc, i, cluster, gas=i >= 125, speed=initial) is None
  assert accelerator_step(ci, cc, 150, cluster, speed=initial) is None


def suggestion(ci):
  status = structs.car.CarOutput().community
  ci.CC.community.write_status(status, ci.CS)
  return status.suggestedKph


@pytest.mark.parametrize(("initial", "cluster", "candidate"), [
  (80, 78, 0), (80, 84.5, 0), (80, 85, 85), (80, 88, 85), (80, 89.5, 85), (80, 90, 90),
  (83, 88, 0), (83, 90, 90), (100, 107, 105), (30, 35, 35), (140, 145, 145), (140, 146, 0),
  (80, float("nan"), 0), (80, float("inf"), 0),
])
def test_release_proposes_only_five_kph_steps(vehicle, initial, cluster, candidate):
  ci, cc = vehicle
  accelerate(ci, cc, cluster, initial)
  assert suggestion(ci) == candidate
  assert ci.CC.community.driver == initial
  assert not cc.cruiseControl.resume


@pytest.mark.parametrize(("cluster", "candidate"), [(90, 0), (104, 0), (107, 105)])
def test_proposal_uses_pre_reduction_driver_speed(vehicle, cluster, candidate):
  ci, cc = vehicle
  speed = 100
  for tick in range(1400):
    ci.CS.out.cruiseState.speed = speed / 3.6
    cc.cruiseControl.communityTargetKph = 80
    if step(ci, cc, tick) == Buttons.SET_DECEL:
      speed -= 1
  assert speed == 80
  assert accelerator_step(ci, cc, 1400, cluster, gas=True) is None
  assert accelerator_step(ci, cc, 1401, cluster) is None
  assert suggestion(ci) == candidate
  assert ci.CC.community.driver == 100 and ci.CC.community.ceiling == 80


@pytest.mark.parametrize("event", ["timeout", "brake", "cancel", "gap", "res", "main", "stale", "disabled",
                                   "scc_off", "aeb", "fcw", "slow", "imperial", "standstill", "gas", "no_can"])
def test_proposal_cancelled(vehicle, event):
  ci, cc = vehicle
  cs = ci.CS
  accelerate(ci, cc)
  assert suggestion(ci) == 85
  cs.out.brakePressed = event == "brake"
  cs.out.stockAeb = event == "aeb"
  cs.out.stockFcw = event == "fcw"
  cs.out.canValid = event != "no_can"
  cs.out.standstill = event == "standstill"
  cc.cruiseControl.cancel = event == "cancel"
  cs.out.cruiseState.enabled = event != "scc_off"
  cc.enabled = event != "disabled"
  cs.is_metric = event != "imperial"
  cs.community_gap = 2 if event == "gap" else 4
  cs.main_buttons.append(int(event == "main"))
  for i in range(151, 660 if event == "timeout" else 152):
    assert accelerator_step(ci, cc, i, 84 if event == "slow" else 88, gas=event == "gas",
                            button=Buttons.RES_ACCEL if event == "res" else Buttons.NONE, age=250_000_000 if event == "stale" else 0) is None
  assert not suggestion(ci)
  assert ci.CC.community.driver in (0, 80)


@pytest.mark.parametrize(("reply", "expected", "commands"), [(88, 85, 3), (85, 85, 0), (83, 83, 0), (79, 79, 0)])
def test_manual_set_requires_scc_feedback_and_never_raises_lower_reply(vehicle, reply, expected, commands):
  ci, cc = vehicle
  accelerate(ci, cc)
  assert accelerator_step(ci, cc, 151, 88, button=Buttons.SET_DECEL) is None
  assert ci.CC.community.driver == 80
  assert ci.CC.community.state == "confirming"
  sent = []
  for tick in range(152, 560):
    button = accelerator_step(ci, cc, tick, 88, speed=80 if tick < 175 else reply)
    if button is not None:
      sent.append(button)
      reply -= 1
  assert ci.CC.community.driver == ci.CC.community.observed == expected
  assert not suggestion(ci)
  assert sent == [Buttons.SET_DECEL] * commands


def test_set_without_response_does_not_adopt_proposal(vehicle):
  ci, cc = vehicle
  accelerate(ci, cc)
  for i in range(151, 440):
    assert accelerator_step(ci, cc, i, 88, button=Buttons.SET_DECEL if i == 151 else Buttons.NONE) is None
  assert not suggestion(ci)
  assert ci.CC.community.driver == 80 and ci.CC.community.state == "timeout"


def test_speed_jump_without_physical_set_is_not_confirmation(vehicle):
  ci, cc = vehicle
  accelerate(ci, cc)
  assert accelerator_step(ci, cc, 151, 88, speed=85) is None
  assert ci.CC.community.driver == 80 and ci.CC.community.state == "unexpected"
  assert not suggestion(ci)


@pytest.mark.parametrize(("delay", "expected"), [(15, 85), (60, 0)])
def test_delayed_scc_override_end_uses_release_speed(vehicle, delay, expected):
  ci, cc = vehicle
  for i in range(150):
    accelerator_step(ci, cc, i, 88, gas=i >= 120)
  for i in range(150, 150 + delay):
    assert accelerator_step(ci, cc, i, 88, mode=2, age=400_000_000) is None
    assert not suggestion(ci)
  assert accelerator_step(ci, cc, 150 + delay, 91) is None
  assert suggestion(ci) == expected


@pytest.mark.parametrize("action", ["long", "repeat", "during_gas"])
def test_manual_adjustments_keep_stock_behavior(vehicle, action):
  ci, cc = vehicle
  accelerate(ci, cc)
  for i in range(151, 250):
    pressed = i == 151 or (action == "repeat" and i == 156) or (action == "long" and i < 215)
    assert accelerator_step(ci, cc, i, 88, speed=88, gas=action == "during_gas" and i == 151,
                            button=Buttons.SET_DECEL if pressed else Buttons.NONE) is None
  assert ci.CC.community.driver == 88 and not suggestion(ci)


def test_out_of_range_set_feedback_latches_error(vehicle):
  ci, cc = vehicle
  accelerate(ci, cc)
  for i in range(151, 330):
    assert accelerator_step(ci, cc, i, 88, speed=111, button=Buttons.SET_DECEL if i == 151 else Buttons.NONE) is None
  assert ci.CC.community.state == "unexpected"
  assert ci.CC.community.driver == 80


def test_set_response_in_button_press_frame(vehicle):
  ci, cc = vehicle
  accelerate(ci, cc)
  for i in range(151, 200):
    assert accelerator_step(ci, cc, i, 88, speed=88, button=Buttons.SET_DECEL if i == 151 else Buttons.NONE) is None
  assert ci.CC.community.driver == 85 and ci.CC.community.observed == 88


def test_interrupted_control_loop_drops_proposal(vehicle):
  ci, cc = vehicle
  accelerate(ci, cc)
  assert suggestion(ci) == 85
  assert accelerator_step(ci, cc, 220, 88) is None
  assert suggestion(ci) == 0
