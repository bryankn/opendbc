import pytest

from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR

# DAS_blindSpotRearLeft/Right: 0 NO_WARNING, 1 WARNING_LEVEL_1, 2 WARNING_LEVEL_2, 3 SNA
# (expected occupied, expected unavailable)
EXPECTED = {
  0: (False, False),
  1: (True, False),
  2: (True, False),
  3: (True, True),  # SNA stays "occupied" for lane change logic, flagged unavailable for the UI
}


def _update(ci, packer, left: int, right: int, t_ns: int):
  addr, dat, bus = packer.make_can_msg("DAS_status", CANBUS.autopilot_party,
                                       {"DAS_blindSpotRearLeft": left, "DAS_blindSpotRearRight": right})
  # CANParser registers messages lazily on first read, so feed the frame twice
  ci.update([(t_ns, [CanData(addr, dat, bus)])])
  return ci.update([(t_ns + 10_000_000, [CanData(addr, dat, bus)])])


@pytest.fixture
def ci_packer():
  CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_3)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_3)
  return CarInterface(CP, CP_SP), CANPacker("tesla_model3_party")


@pytest.mark.parametrize("left", range(4))
@pytest.mark.parametrize("right", range(4))
def test_blindspot_values(ci_packer, left, right):
  ci, packer = ci_packer
  cs, cs_sp = _update(ci, packer, left, right, 1_000_000_000)
  assert (cs.leftBlindspot, cs_sp.leftBlindspotUnavailable) == EXPECTED[left]
  assert (cs.rightBlindspot, cs_sp.rightBlindspotUnavailable) == EXPECTED[right]


def test_lane_change_inputs_unchanged_for_sna(ci_packer):
  # Regression guard: the display hint must not turn SNA into "clear" for lane change logic.
  ci, packer = ci_packer
  cs, _ = _update(ci, packer, 3, 3, 1_000_000_000)
  assert cs.leftBlindspot and cs.rightBlindspot


def test_sna_to_valid_and_back(ci_packer):
  # Observed on HW2.5: SNA off-highway, valid values on lane-change-eligible roads
  ci, packer = ci_packer
  t = 1_000_000_000
  seq = [(3, 3), (0, 0), (0, 1), (0, 0), (3, 3)]
  out = []
  for left, right in seq:
    cs, cs_sp = _update(ci, packer, left, right, t)
    out.append((cs.rightBlindspot, cs_sp.rightBlindspotUnavailable))
    t += 500_000_000
  assert out == [(True, True), (False, False), (True, False), (False, False), (True, True)]
