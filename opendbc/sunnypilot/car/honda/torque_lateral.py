"""
Runs mvl-boston's HondaLateralModel (opendbc/car/honda/lateral_model.py, copied unmodified from sp-steer 1c8c47d02)
for the Civic 2022 on torque control. It learns this car's lateral accel per unit torque by speed, swaps that into the
feedforward, and replaces the STEER_DELTA rate limit with a lateral jerk limit (loosened below, TorqueLateralModel).
"""
import numpy as np

from opendbc.car import structs
from opendbc.car.honda.lateral_model import HondaLateralModel
from opendbc.car.honda.values import CAR

SAVE_INTERVAL = 6000  # frames, 60 s


class LateralModelStore:
  """Keeps the learned tables across drives. Needs KEY registered as JSON in openpilot's params_keys.h; without it
  (or without openpilot) every drive starts from latAccelFactor at all speeds."""
  KEY = "HondaLateralModel"

  def __init__(self):
    self.params = None
    try:
      from openpilot.common.params import Params
      params = Params()
      params.check_key(self.KEY)
      self.params = params
    except Exception:  # must never take the car controller down
      pass

  def load(self) -> dict:
    values = self.params.get(self.KEY) if self.params is not None else None
    return values if isinstance(values, dict) else {}

  def save(self, values: dict) -> None:
    if self.params is not None:
      self.params.put(self.KEY, values)


class TorqueLateralModel(HondaLateralModel):
  """The jerk and accel limits divide by the learned gain, so a gain learned above latAccelFactor (6.4 against 3.125 at
  60 mph) slows the torque ramp and caps the torque at about half, too little to recover from a bump mid-curve. Limit
  with latAccelFactor there; the feedforward keeps the learned gain."""
  def _limit_gain(self, v_ego):
    return min(self.gain(v_ego), self.lat_accel_factor)

  # only limit() uses these two
  def lat_accel_from_torque(self, torque, v_ego):
    return self._limit_gain(v_ego) * float(torque)

  def torque_from_lat_accel(self, lat_accel, v_ego):
    return float(lat_accel) / self._limit_gain(v_ego)


class TorqueLateralCarController:
  frame: int
  last_torque: float

  def __init__(self, CP: structs.CarParams):
    self.lat_model = None
    self.reported_torque = 0.0
    if CP.carFingerprint == CAR.HONDA_CIVIC_2022 and CP.lateralTuning.which() == 'torque':
      self.lat_model_store = LateralModelStore()
      self.lat_model = TorqueLateralModel(CP.lateralTuning.torque.latAccelFactor, self.lat_model_store.load().get)

  def update_torque_lateral(self, CC, CS) -> float:
    """Returns the torque to send. Also sets last_torque (what the EPS acted on) and reported_torque
    (the request less any limiting, so controlsd and torqued don't see the feedforward swap as limiting)."""
    assert self.lat_model is not None
    actuators = CC.actuators
    corrected = self.lat_model.update(actuators.torque, self.last_torque, CC.latActive, CS.steer_control_active, CS.out.steeringPressed,
                                      CS.out.vEgo, actuators.curvature, CC.currentCurvature, CS.out.steeringAngleDeg, CS.out.steeringRateDeg)
    limited = self.lat_model.limit(corrected, self.last_torque, CS.out.vEgo)
    wire_limit = self.lat_model.wire_limit
    limited = float(np.clip(limited, -wire_limit, wire_limit))
    self.last_torque = limited if CS.steer_control_active else 0.0
    self.reported_torque = self.lat_model.reported_torque(actuators.torque, corrected, self.last_torque, wire_limit)

    if self.frame % SAVE_INTERVAL == SAVE_INTERVAL // 2:
      self.lat_model_store.save(self.lat_model.learned_values())
    return limited
