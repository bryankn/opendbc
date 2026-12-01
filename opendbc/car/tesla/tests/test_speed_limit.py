import pytest

from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR

# DAS_fusedSpeedLimit: 5 bits, factor 5; value table 0 UNKNOWN_SNA, 31 NONE
# DI_speedUnits: 0 MPH, 1 KPH


def _update(ci, packer, fused_raw: int, units: int):
  das = packer.make_can_msg("DAS_status", CANBUS.autopilot_party, {"DAS_fusedSpeedLimit": fused_raw * 5})
  di = packer.make_can_msg("DI_state", CANBUS.party, {"DI_speedUnits": units})
  frames = [CanData(*das), CanData(*di)]
  # CANParser registers messages lazily on first read, so feed the frames twice
  ci.update([(1_000_000_000, frames)])
  return ci.update([(1_010_000_000, frames)])


@pytest.fixture
def ci_packer():
  CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_3)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_3)
  return CarInterface(CP, CP_SP), CANPacker("tesla_model3_party")


@pytest.mark.parametrize("units", [0, 1])
@pytest.mark.parametrize("raw", [0, 31])
def test_sna_and_none_are_no_limit(ci_packer, raw, units):
  ci, packer = ci_packer
  _, cs_sp = _update(ci, packer, raw, units)
  assert cs_sp.speedLimit == 0  # NONE used to come through as 155


@pytest.mark.parametrize("raw,kph", [(6, 30), (10, 50), (16, 80), (20, 100), (26, 130), (30, 150)])
def test_kph_limits(ci_packer, raw, kph):
  ci, packer = ci_packer
  _, cs_sp = _update(ci, packer, raw, units=1)
  assert cs_sp.speedLimit == pytest.approx(kph * CV.KPH_TO_MS)


def test_mph_limit(ci_packer):
  ci, packer = ci_packer
  _, cs_sp = _update(ci, packer, 13, units=0)
  assert cs_sp.speedLimit == pytest.approx(65 * CV.MPH_TO_MS)
