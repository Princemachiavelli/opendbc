import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import create_es_lkas_alert
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags, SubaruSafetyFlags

GearShifter = structs.CarState.GearShifter
VisualAlert = structs.CarControl.HUDControl.VisualAlert


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruGear(unittest.TestCase):
  # raw Transmission.Gear values on platforms with the global DBC
  PARK, REVERSE, NEUTRAL, DRIVE = 4, 3, 2, 121
  MANUAL_STEPS = [129 + 8 * step for step in range(1, 9)]  # simulated CVT steps 1-8, reported in manual (paddle) mode

  def _gear_shifter(self, platform, raw_gear):
    CI = CarInterface(CarInterface.get_non_essential_params(platform))
    packer = CANPacker(DBC[platform][Bus.pt])
    CI.update([])  # register the signals before feeding CAN
    msg = packer.make_can_msg("Transmission", 0, {"Gear": raw_gear})
    return CI.update([(0, [msg])]).gearShifter

  def test_drive_and_manual_mode_are_drive(self):
    # openpilot raises wrongGear for anything but drive, so manual mode must not decode to something else
    for platform in CAR:
      if CarInterface.get_non_essential_params(platform).flags & (SubaruFlags.PREGLOBAL | SubaruFlags.HYBRID):
        continue
      for raw in (self.DRIVE, *self.MANUAL_STEPS):
        with self.subTest(platform=platform, raw=raw):
          assert self._gear_shifter(platform, raw) == GearShifter.drive

  def test_other_gears_are_not_drive(self):
    for gear, raw in ((GearShifter.park, self.PARK), (GearShifter.reverse, self.REVERSE),
                      (GearShifter.neutral, self.NEUTRAL), (GearShifter.unknown, 0), (GearShifter.unknown, 200)):
      with self.subTest(gear=gear, raw=raw):
        assert self._gear_shifter(CAR.SUBARU_OUTBACK, raw) == gear


class TestSubaruAscentLkasAlert(unittest.TestCase):
  def _decode(self, msg):
    addr, dat, bus = msg
    assert addr == 0x3C4 and bus == 0
    parser = CANParser(DBC[CAR.SUBARU_ASCENT_2023][Bus.pt], [("ES_LKAS_Alert", 0)], 0)
    parser.update([(0, [(addr, dat, 0)])])
    return parser.vl["ES_LKAS_Alert"]

  def test_flag_detection(self):
    fp_with = {0: {}, 1: {}, 2: {0x3C4: 8}}
    cp_with = CarInterface.get_params(CAR.SUBARU_ASCENT_2023, fp_with, [], False, False, False)
    assert cp_with.flags & SubaruFlags.ASCENT_LKAS_ALERT
    assert cp_with.safetyConfigs[0].safetyParam & SubaruSafetyFlags.ASCENT_LKAS_ALERT

    fp_without = {0: {}, 1: {}, 2: {}}
    cp_without = CarInterface.get_params(CAR.SUBARU_ASCENT_2023, fp_without, [], False, False, False)
    assert not (cp_without.flags & SubaruFlags.ASCENT_LKAS_ALERT)
    assert not (cp_without.safetyConfigs[0].safetyParam & SubaruSafetyFlags.ASCENT_LKAS_ALERT)

  def test_suppress_hands_on_and_preserve_real_alerts(self):
    packer = CANPacker(DBC[CAR.SUBARU_ASCENT_2023][Bus.pt])
    base = {
      "COUNTER": 5, "Signal1": 0, "LKAS_Alert": 0, "LKAS_Alert_Msg": 1,
      "LKAS_HUD_Lights": 4, "ACC_Lead_LED": 1, "Signal2": 0,
    }

    # Hands-on popup + yellow HUD suppressed while openpilot actively steers
    out = self._decode(create_es_lkas_alert(packer, base, True, VisualAlert.none))
    assert out["COUNTER"] == 5 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0 and out["ACC_Lead_LED"] == 1

    # Red flashing hands-on + chime suppressed while openpilot actively steers
    flashing = dict(base, LKAS_Alert=28, LKAS_Alert_Msg=7, LKAS_HUD_Lights=48)
    out = self._decode(create_es_lkas_alert(packer, flashing, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Stock LKAS-disabled chime + yellow rapid flash (observed on Ascent 2023 when EyeSight drops out) suppressed
    lkas_off = dict(base, LKAS_Alert=27, LKAS_Alert_Msg=0, LKAS_HUD_Lights=2)
    out = self._decode(create_es_lkas_alert(packer, lkas_off, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Escalated hands-on beep + red 4-LED flash (observed as (30, 0, 48) on Ascent 2023) suppressed
    red_hands_on = dict(base, LKAS_Alert=30, LKAS_Alert_Msg=0, LKAS_HUD_Lights=48)
    out = self._decode(create_es_lkas_alert(packer, red_hands_on, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    yellow_flash = dict(base, LKAS_Alert=0, LKAS_Alert_Msg=0, LKAS_HUD_Lights=2)
    out = self._decode(create_es_lkas_alert(packer, yellow_flash, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Lead car change chime (25) is preserved
    lead_chime = dict(base, LKAS_Alert=25, LKAS_Alert_Msg=0, LKAS_HUD_Lights=0)
    out = self._decode(create_es_lkas_alert(packer, lead_chime, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 25 and out["ACC_Lead_LED"] == 1

    # Passed through unchanged when disengaged or when openpilot itself asks for steering
    out = self._decode(create_es_lkas_alert(packer, base, False, VisualAlert.none))
    assert out["LKAS_Alert_Msg"] == 1 and out["LKAS_HUD_Lights"] == 4
    out = self._decode(create_es_lkas_alert(packer, base, True, VisualAlert.steerRequired))
    assert out["LKAS_Alert_Msg"] == 1 and out["LKAS_HUD_Lights"] == 4

    # Non-hands-on safety alerts (e.g., Stay_Alert / Lead_Vehicle_Start_Alert / red FCW) pass through untouched
    real_alert = dict(base, LKAS_Alert=13, LKAS_Alert_Msg=0, LKAS_HUD_Lights=16)
    out = self._decode(create_es_lkas_alert(packer, real_alert, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 13 and out["LKAS_HUD_Lights"] == 16
