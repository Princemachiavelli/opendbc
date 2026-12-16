import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruBsmUnavailable(unittest.TestCase):
  def _make_state(self, has_bsm: bool):
    fingerprint = {0: {0x228: 8} if has_bsm else {}, 1: {}, 2: {}}
    cp = CarInterface.get_params(CAR.SUBARU_ASCENT, fingerprint, [], False, False, False)
    assert bool(cp.flags & SubaruFlags.HAS_BSM) == has_bsm
    cs = CarState(cp)
    parsers = cs.get_can_parsers(cp)
    packer = CANPacker(DBC[CAR.SUBARU_ASCENT][Bus.pt])
    return cs, parsers, packer

  def test_no_bsm_hardware_never_sets_unavailable(self):
    cs, parsers, _ = self._make_state(has_bsm=False)
    out = cs.update(parsers)
    assert not out.bsmUnavailable
    assert not out.leftBlindspot
    assert not out.rightBlindspot

  def test_bsm_alive_and_timeout_transition(self):
    cs, parsers, packer = self._make_state(has_bsm=True)
    # Prime lazy BSD_RCTA registration before any frames arrive
    out0 = cs.update(parsers)
    assert out0.bsmUnavailable

    # Send valid BSD_RCTA frames (rolling counter + valid Subaru checksum)
    for i in range(4):
      t = (1 + i) * 100_000_000  # 100ms apart
      msg = packer.make_can_msg("BSD_RCTA", 0, {"COUNTER": i, "L_ADJACENT": 1, "R_APPROACHING": 1})
      parsers[Bus.pt].update([(t, [msg])])
      out = cs.update(parsers)
    assert not out.bsmUnavailable
    assert out.leftBlindspot
    assert out.rightBlindspot

    # Advance bus time far past BSD_RCTA timeout without sending BSD_RCTA
    other = packer.make_can_msg("Throttle", 0, {"COUNTER": 0, "Throttle_Pedal": 0})
    parsers[Bus.pt].update([(30_000_000_000, [other])])
    out_stale = cs.update(parsers)
    assert out_stale.bsmUnavailable
    assert not out_stale.leftBlindspot
    assert not out_stale.rightBlindspot
