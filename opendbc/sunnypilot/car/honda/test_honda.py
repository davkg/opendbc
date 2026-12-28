"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace

from opendbc.testing import parameterized

from opendbc.car import gen_empty_fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR
from opendbc.sunnypilot.car.honda.eps_mod import EpsModCarController

CarFw = CarParams.CarFw


class TestHondaEpsMod(unittest.TestCase):

  @parameterized("car_name, fw", [(CAR.HONDA_CIVIC, b'39990-TBA,A030\x00\x00'), (CAR.HONDA_CIVIC, b'39990-TBA-A030\x00\x00'),
                                  (CAR.HONDA_CLARITY, b'39990-TRW-A020\x00\x00'), (CAR.HONDA_CLARITY, b'39990,TRW,A020\x00\x00')])
  def test_eps_mod_fingerprint(self, car_name, fw):
    fingerprint = gen_empty_fingerprint()
    car_fw = [CarFw(ecu="eps", fwVersion=fw)]

    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, car_fw, False, False, False)
    _ = CarInterface.get_params_sp(CP, car_name, fingerprint, car_fw, False, False, False)

    self.assertFalse(CP.dashcamOnly)

  @parameterized("fw, expected", [(b'39990-TBA,A030\x00\x00', [3840, 2560, -2898, -3840]),  # modified: nonlinear lookup
                                  (b'39990-TBA-A030\x00\x00', None)])  # stock: no lookup, upstream STEER_MAX applies
  def test_eps_mod_apply_torque(self, fw, expected):
    car_name = CAR.HONDA_CIVIC
    fingerprint = gen_empty_fingerprint()
    car_fw = [CarFw(ecu="eps", fwVersion=fw)]

    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, car_fw, False, False, False)
    CP.carFw = car_fw
    CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, car_fw, False, False, False)

    CC = EpsModCarController(CP, CP_SP)
    if expected is None:
      self.assertIsNone(CC.eps_mod_lookup)
      return
    for limited_torque, exp in zip([-1.0, -0.32, 0.5, 1.2], expected, strict=True):
      self.assertEqual(CC.get_apply_torque(limited_torque), exp)


class TestHondaTorqueLateral(unittest.TestCase):
  @staticmethod
  def _controller(car_name, fw=b'39990-T56-A040\x00\x00'):
    fingerprint = gen_empty_fingerprint()
    car_fw = [CarFw(ecu="eps", fwVersion=fw)]
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, car_fw, False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, car_fw, False, False, False)
    return CP, CarInterface(CP, CP_SP).CC

  @parameterized("fw", [(b'39990-T56-A040\x00\x00',), (b'39990-T56,A040\x00\x00',)])
  def test_civic_2022_runs_lateral_model(self, fw):
    CP, CC = self._controller(CAR.HONDA_CIVIC_2022, fw)
    self.assertEqual(CP.lateralTuning.which(), 'torque')
    self.assertIsNotNone(CC.lat_model)
    self.assertAlmostEqual(CC.lat_model.lat_accel_factor, CP.lateralTuning.torque.latAccelFactor, places=5)

  @parameterized("car_name", [(CAR.HONDA_CIVIC_BOSCH,), (CAR.HONDA_ACCORD_11G,)])
  def test_other_hondas_unchanged(self, car_name):
    self.assertIsNone(self._controller(car_name)[1].lat_model)

  def _run(self, CC, request, active, frames):
    # straight road, so the model adds no feedforward of its own
    control = SimpleNamespace(actuators=SimpleNamespace(torque=request, curvature=0.0), latActive=True, currentCurvature=0.0)
    out = SimpleNamespace(steeringPressed=False, vEgo=20.0, steeringAngleDeg=0.0, steeringRateDeg=0.0)
    return [CC.update_torque_lateral(control, SimpleNamespace(steer_control_active=active, out=out)) for _ in range(frames)]

  def test_ramps_to_request_then_reports_no_limiting(self):
    _, CC = self._controller(CAR.HONDA_CIVIC_2022)
    sent = self._run(CC, 0.3, True, 1)
    self.assertLess(sent[0], 0.3)
    self.assertGreater(abs(CC.reported_torque - 0.3), 1e-2)
    sent = self._run(CC, 0.3, True, 100)
    self.assertAlmostEqual(sent[-1], 0.3, places=3)
    self.assertAlmostEqual(CC.reported_torque, 0.3, places=3)

  def _ramp(self, gain, v_ego):
    """Limiter output for a full-torque step, with the gain table learned to one value."""
    _, CC = self._controller(CAR.HONDA_CIVIC_2022)
    CC.lat_model.gains = [gain] * len(CC.lat_model.gains)
    out = [0.0]
    for _ in range(100):
      out.append(CC.lat_model.limit(1.0, out[-1], v_ego))
    return out

  def test_high_learned_gain_does_not_tighten_limits(self):
    self.assertEqual(self._ramp(6.4, 27.0), self._ramp(3.125, 27.0))
    self.assertGreater(self._ramp(6.4, 27.0)[-1], 0.95)

  def test_low_learned_gain_still_sets_limits(self):
    self.assertGreater(self._ramp(1.4, 9.0)[10], 2 * self._ramp(3.125, 9.0)[10])

  def test_no_windup_while_eps_inactive(self):
    _, CC = self._controller(CAR.HONDA_CIVIC_2022)
    sent = self._run(CC, 1.0, False, 100)
    self.assertLess(max(sent), 0.1)
    self.assertEqual(CC.last_torque, 0.0)


if __name__ == "__main__":
  unittest.main()
