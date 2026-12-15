#!/usr/bin/env python3
import random
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
import opendbc.safety.tests.hyundai_common as hyundai_common


class TestHyundaiSafety(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485)}  # LKAS11
  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 7
  MAX_TORQUE_LOOKUP = [0], [384]
  MAX_RT_DELTA = 112
  DRIVER_TORQUE_ALLOWANCE = 50
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  def _button_msg(self, buttons, main_button=0, bus=0):
    values = {"CF_Clu_CruiseSwState": buttons, "CF_Clu_CruiseSwMain": main_button}
    return self.packer.make_can_msg_safety("CLU11", bus, values)

  def _user_gas_msg(self, gas):
    values = {"CF_Ems_AclAct": gas}
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_brake_msg(self, brake):
    values = {"DriverOverride": 2 if brake else random.choice((0, 1, 3))}
    return self.packer.make_can_msg_safety("TCS13", 0, values)

  def _speed_msg(self, speed):
    # safety doesn't scale, so undo the scaling. It only reads two wheels
    values = {"WHL_SPD_%s" % s: speed * 0.03125 for s in ("FL", "RR")}
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": enable}
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _torque_driver_msg(self, torque):
    values = {"CR_Mdps_StrColTq": torque}
    return self.packer.make_can_msg_safety("MDPS12", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"CR_Lkas_StrToqReq": torque, "CF_Lkas_ActToi": steer_req}
    return self.packer.make_can_msg_safety("LKAS11", 0, values)

  def test_other_gas_msgs_ignored(self):
    # E_EMS11 shares the gas RX slot, but is only parsed with the EV or hybrid gas flags
    if self.SAFETY_PARAM & (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.HYBRID_GAS):
      raise unittest.SkipTest
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("E_EMS11", 0, {"Accel_Pedal_Pos": 1, "CR_Vcu_AccPedDep_Pos": 1})))
    self.assertFalse(self.safety.get_gas_pressed_prev())


class TestHyundaiCommunity(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCommunity
  SAFETY_PARAM = 4 << 11
  scc_counter = 0

  def _rx_check_msg(self, addr, bus, values=None):
    if addr == 0x420:
      self.scc_counter = (self.scc_counter + 1) % 16
      values = {"AliveCounterACC": self.scc_counter, **(values or {})}
    return super()._rx_check_msg(addr, bus, values)

  def _feed(self, start, end, speed=80, gap=4, standstill=False, display=0):
    for i in range(start, end):
      self.safety.set_timer(i * 20000)
      values = {"MainMode_ACC": 1, "VSetDis": speed, "TauGapSet": gap, "AliveCounterACC": i % 16, "SCCInfoDisplay": 4 if standstill else display}
      for msg in (self._user_gas_msg(0), self._torque_driver_msg(0), self._button_msg(int(i == 1)), self._speed_msg(0 if standstill else 2560),
                  self._user_brake_msg(False), self._pcm_status_msg(1), self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, values)):
        self.assertTrue(self._rx(msg))

  def _send(self, button):
    # Do not advance the physical switch's receive counter when an outgoing command is tested.
    packer = common.CANPackerSafety(self.DBC)
    return self._tx(packer.make_can_msg_safety("CLU11", self.BUTTONS_TX_BUS, {"CF_Clu_CruiseSwState": button}))

  def test_button_sends(self):
    buttons = hyundai_common.Buttons
    self.assertFalse(self._send(buttons.SET))
    self.assertFalse(self._send(buttons.RESUME))
    self._feed(1, 70)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._send(buttons.RESUME))
    self.assertFalse(self._send(3))
    self.assertTrue(self._send(buttons.SET))
    self._feed(70, 105)
    self.assertFalse(self._send(buttons.SET))  # no acknowledgement
    self._feed(105, 106, 79)
    self.assertTrue(self._send(buttons.RESUME))
    self._feed(106, 108, 80)
    self.assertFalse(self._send(buttons.SET))  # rate limit
    self._feed(108, 140)
    self.assertFalse(self._send(buttons.RESUME))  # driver's original limit
    self.assertTrue(self._send(buttons.SET))

  def test_community_interventions(self):
    for event in ("gas", "brake", "manual", "disengage", "gap", "stale", "speed", "imperial", "relay", "controls", "cancel"):
      with self.subTest(event=event):
        self.setUp()
        self._feed(1, 70)
        self.assertTrue(self._send(hyundai_common.Buttons.SET))
        self._feed(70, 110, 79)
        if event == "cancel":
          self.assertTrue(self._send(hyundai_common.Buttons.CANCEL))
          self._feed(110, 180, 79)
        elif event == "stale":
          self.safety.set_timer(3000000)
        elif event == "gap":
          self._feed(110, 111, 79, gap=2)
        elif event == "controls":
          self.safety.set_controls_allowed(False)
        elif event == "relay":
          self.safety.set_relay_malfunction(True)
        else:
          msg = {"gas": lambda: self._user_gas_msg(1), "brake": lambda: self._user_brake_msg(True),
                 "manual": lambda: self._button_msg(2), "disengage": lambda: self._pcm_status_msg(0), "speed": lambda: self._speed_msg(0),
                 "imperial": lambda: self.packer.make_can_msg_safety("CLU11", 0, {"CF_Clu_SPEED_UNIT": 1})}[event]()
          self.assertTrue(self._rx(msg))
        self.assertFalse(self._send(hyundai_common.Buttons.SET))
        self.assertFalse(self._send(hyundai_common.Buttons.RESUME))

  def test_community_standstill(self):
    self._feed(1, 70, standstill=True)
    self.assertFalse(self._send(hyundai_common.Buttons.SET))
    self.assertTrue(self._send(hyundai_common.Buttons.RESUME))
    self.assertTrue(self._rx(self._pcm_status_msg(0)))
    self.assertFalse(self._send(hyundai_common.Buttons.RESUME))

  def test_community_unexpected_speed_and_late_ack(self):
    for late in (False, True):
      self.setUp()
      self._feed(1, 70)
      self.assertTrue(self._send(hyundai_common.Buttons.SET))
      if late:
        self._feed(70, 170)
      self._feed(170 if late else 70, 245, 79 if late else 84)
      self.assertFalse(self._send(hyundai_common.Buttons.RESUME))
      self.assertFalse(self._send(hyundai_common.Buttons.SET))

  def test_community_main_and_hda(self):
    self.assertTrue(self._rx(self._button_msg(0, main_button=1)))
    for main in (0, 1):
      msg = self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": main, "AliveCounterACC": main+1})
      self.assertTrue(self._rx(msg))
      self.assertFalse(self.safety.get_controls_allowed())
      for addr in (0x340, 0x485):
        self.assertEqual(self.safety.safety_fwd_hook(2, addr), -1)
      self.assertEqual(self.safety.safety_fwd_hook(0, 0x251), 2)

  def test_main_steering(self):
    for event in ("off", "cancel", "brake", "pcm", "timeout", "button_missing", "held", "stale", "wrong_bus", "startup", "no_gap",
                  "expired", "brake_at_press", "counter_wrap"):
      with self.subTest(event=event):
        self.setUp()
        param = self.SAFETY_PARAM | 0x4000
        if event == "no_gap":
          param &= ~(7 << 11)
        self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
        self.safety.init_tests()
        for i in range(1, 12):
          self.safety.set_timer(i * 20000)
          pressed = (i == 8 and event != "button_missing") or event == "held"
          main = (i >= 9 and event != "expired") or event == "startup"
          bus = 2 - self.SCC_BUS if event == "wrong_bus" and main else self.SCC_BUS
          for msg in (self._user_gas_msg(0), self._torque_driver_msg(0), self._button_msg(0, main_button=pressed),
                      self._speed_msg(2560), self._user_brake_msg(event == "brake_at_press" and i == 8), self._pcm_status_msg(False)):
            if event != "stale" or i == 1 or msg[0].addr != 0x421:
              self.assertTrue(self._rx(msg))
          self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC11", bus, {"MainMode_ACC": main, "AliveCounterACC": i})))
          if i < 9:
            self.assertFalse(self.safety.get_controls_allowed())
        if event == "expired":
          for i in range(12, 18):
            self.safety.set_timer(i * 20000)
            for msg in (self._user_gas_msg(0), self._torque_driver_msg(0), self._button_msg(0), self._speed_msg(2560),
                        self._user_brake_msg(False), self._pcm_status_msg(False)):
              self.assertTrue(self._rx(msg))
            self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": i == 17, "AliveCounterACC": i % 16})))
        if event in ("button_missing", "held", "stale", "wrong_bus", "startup", "expired", "brake_at_press"):
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self._tx(self._torque_cmd_msg(1)))
          continue
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self._tx(self._torque_cmd_msg(1)))
        for button in (1, 2, 4):
          self.assertFalse(self._send(button))
        if event == "off":
          self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"AliveCounterACC": 12})))
        elif event == "cancel":
          self.assertTrue(self._rx(self._button_msg(4)))
        elif event == "brake":
          self.assertTrue(self._rx(self._user_brake_msg(True)))
          self.assertTrue(self._rx(self._user_brake_msg(False)))
        elif event == "pcm":
          self.assertTrue(self._rx(self._button_msg(2)))
          self.assertTrue(self._rx(self._pcm_status_msg(True)))
          self.assertTrue(self.safety.get_controls_allowed())
        elif event == "timeout":
          self.safety.set_timer(500000)
          self.assertFalse(self._tx(self._torque_cmd_msg(2)))
        elif event == "counter_wrap":
          # SCC12 may roll from 14 to 0. A single discontinuity is valid under the stock RX checks.
          for counter in (11, 12, 13, 14, 0, 1):
            self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, {"CR_VSM_Alive": counter})))
            self.assertTrue(self.safety.get_controls_allowed())
          continue
        else:
          continue
        self.assertTrue(self._rx(self._pcm_status_msg(False)))
        self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": 1, "AliveCounterACC": 13})))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self._tx(self._torque_cmd_msg(1)))

  def test_gap_steering_resume(self):
    for case in ("resume", "short", "stuck", "disabled", "startup", "brake", "cancel", "gas", "stale", "stop", "main_off",
                 "scc", "wrong_bus", "held", "dropped_button", "repeated"):
      with self.subTest(case=case):
        self.setUp()
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | (0x4000 if case == "disabled" else 0xC000))
        self.safety.init_tests()
        release = 20 + {"short": 49, "stuck": 150, "resume": 50}.get(case, 60)
        last_release = release + 65 if case == "repeated" else release
        for i in range(1, last_release + 3):
          self.safety.set_timer(i * 20000)
          main = (case == "startup" or i >= 9) and not (case == "main_off" and i == 35)
          gap = (20 <= i < release) or (case == "held" and 11 <= i < 20) or (release + 5 <= i < last_release)
          cancel = (i == 13 and case != "held") or (case == "cancel" and i == 35) or i in (release + 1, last_release + 1)
          brake = (case == "held" and i == 13) or (case == "brake" and i == 35)
          switch = 4 if cancel else 3 if gap else 0
          bus = 2 if case == "wrong_bus" and gap else 0
          for msg in (self._user_gas_msg(int(case == "gas" and i == 35)), self._torque_driver_msg(0),
                      self._speed_msg(0 if case == "stop" and i == 35 else 2560), self._user_brake_msg(brake),
                      self._pcm_status_msg(case == "scc" and i == 40),
                      self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": main, "AliveCounterACC": i % 16}),
                      self._button_msg(switch, main_button=int(i == 8), bus=bus)):
            if case == "stale" and 30 <= i <= 38 and msg[0].addr == 0x420:
              continue
            if case == "dropped_button" and i == 35 and msg[0].addr == 0x4F1:
              continue
            self._rx(msg)
          if i >= 15:
            expected = i in (release, last_release) and case in ("resume", "repeated")
            self.assertEqual(self.safety.get_controls_allowed(), expected, (case, i))
            if i in (release, last_release):
              self.assertEqual(self._tx(self._torque_cmd_msg(1)), expected)
              for b in (1, 2, 3, 4):
                self.assertFalse(self._send(b))

  def test_moving_fault_does_not_change_stock_resume(self):
    self._feed(1, 70)
    self.assertTrue(self._send(hyundai_common.Buttons.SET))
    self._feed(70, 170)
    self.assertFalse(self._send(hyundai_common.Buttons.SET))
    self._feed(170, 190, standstill=True, gap=2)
    self.assertTrue(self._send(hyundai_common.Buttons.RESUME))

  def test_community_invalid_parameters(self):
    for param in (0, 5 << 11, self.SAFETY_PARAM | 0x8000, self.SAFETY_PARAM | HyundaiSafetyFlags.LONG,
                  self.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
      self.assertEqual(self.safety.get_rx_checks_len(), 0)
      self.assertFalse(self._send(hyundai_common.Buttons.SET))


class TestHyundaiCommunityCamera(TestHyundaiCommunity):
  SAFETY_PARAM = (4 << 11) | HyundaiSafetyFlags.CAMERA_SCC
  BUTTONS_TX_BUS = 2
  SCC_BUS = 2


class TestHyundaiCommunityLegacy(TestHyundaiCommunity):
  SAFETY_PARAM = (4 << 11) | HyundaiSafetyFlags.COMMUNITY_LEGACY


class TestHyundaiCommunityHybrid(TestHyundaiCommunity):
  SAFETY_PARAM = (4 << 11) | HyundaiSafetyFlags.HYBRID_GAS

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("E_EMS11", 0, {"CR_Vcu_AccPedDep_Pos": gas})


class TestHyundaiCommunityEV(TestHyundaiCommunity):
  SAFETY_PARAM = (4 << 11) | HyundaiSafetyFlags.EV_GAS

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("E_EMS11", 0, {"Accel_Pedal_Pos": gas})


class TestHyundaiSafetyAltLimits(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

class TestHyundaiSafetyAltLimits2(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS_2

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [170]

class TestHyundaiSafetyCameraSCC(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.CAMERA_SCC

  BUTTONS_TX_BUS = 2  # tx on 2, rx on 0
  SCC_BUS = 2  # rx on 2

class TestHyundaiSafetyFCEV(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL": gas}
    return self.packer.make_can_msg_safety("FCEV_ACCELERATOR", 0, values)


class TestHyundaiLegacySafety(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy

class TestHyundaiLegacySafetyEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS

  def _user_gas_msg(self, gas):
    values = {"Accel_Pedal_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLegacySafetyHEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.HYBRID_GAS

  def _user_gas_msg(self, gas):
    values = {"CR_Vcu_AccPedDep_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLongitudinalSafety(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0], [0x38D, 0], [0x483, 0], [0x7D0, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x421, 0x420, 0x50A, 0x389]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  def test_button_sends(self):
    # buttons aren't restricted with openpilot longitudinal
    for btn in range(8):
      self.assertTrue(self._tx(self._button_msg(btn)))

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _fca11_msg(self, idx=0, vsm_aeb_req=False, fca_aeb_req=False, aeb_decel=0):
    values = {
      "CR_FCA_Alive": idx % 0xF,
      "FCA_Status": 2,
      "CR_VSM_DecCmd": aeb_decel,
      "CF_VSM_DecCmdAct": int(vsm_aeb_req),
      "FCA_CmdAct": int(fca_aeb_req),
    }
    return self.packer.make_can_msg_safety("FCA11", 0, values)

  def test_no_aeb_fca11(self):
    self.assertTrue(self._tx(self._fca11_msg()))
    self.assertFalse(self._tx(self._fca11_msg(vsm_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(fca_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(aeb_decel=1.0)))

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


class TestHyundaiLongitudinalSafetyCameraSCC(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC

  TX_MSGS = [[0x340, 0], [0x4F1, 2], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x420, 0x421, 0x50A, 0x389]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self):
    pass


class TestHyundaiSafetyFCEVLong(TestHyundaiLongitudinalSafety, TestHyundaiSafetyFCEV):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS | HyundaiSafetyFlags.LONG


if __name__ == "__main__":
  unittest.main()
