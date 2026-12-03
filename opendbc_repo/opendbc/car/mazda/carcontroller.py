from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.values import CarControllerParams, Buttons, MazdaFlags

VisualAlert = structs.CarControl.HUDControl.VisualAlert


def _limit_ti_eps_torque(target: int, last: int, ti_torque: int, delta_up: int, delta_down: int) -> int:
  """Rate-limit the parallel EPS CAM_LKAS command on TI cars while keeping it strictly between 0 and ti_torque."""
  if ti_torque == 0:
    return 0
  lo, hi = (0, ti_torque) if ti_torque > 0 else (ti_torque, 0)
  target = max(lo, min(hi, target))
  step_hi = max(last, 0) + delta_up if target >= last else last
  step_lo = min(last, 0) - delta_up if target <= last else last
  if last > 0 and target < last:
    step_lo = max(step_lo, last - delta_down)
  elif last < 0 and target > last:
    step_hi = min(step_hi, last + delta_down)
  out = max(step_lo, min(step_hi, target))
  return max(lo, min(hi, out))


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.eps_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0
    self.params = CarControllerParams(CP)
    self.torque_interceptor = bool(CP.flags & MazdaFlags.TORQUE_INTERCEPTOR)

  def update(self, CC, CS, now_nanos):
    _projection = self.learning_projection_observer
    if _projection is not None:
      _projection.begin(CC.actuators.torque, self.frame)
    can_sends = []

    apply_torque = 0

    if CC.latActive:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      if _projection is not None:
        _projection.input(new_torque, self.params.STEER_MAX, self.apply_torque_last, CS.out.steeringTorque, self.params, limiter='driver')
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      CS.out.steeringTorque, self.params)

    if CC.cruiseControl.cancel:
      # If brake is pressed, let us wait >70ms before trying to disable crz to avoid
      # a race condition with the stock system, where the second cancel from openpilot
      # will disable the crz 'main on'. crz ctrl msg runs at 50hz. 70ms allows us to
      # read 3 messages and most likely sync state before we attempt cancel.
      self.brake_counter = self.brake_counter + 1
      if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
        # Cancel Stock ACC if it's enabled while OP is disengaged
        # Send at a rate of 10hz until we sync with stock ACC state
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    else:
      self.brake_counter = 0
      if CC.cruiseControl.resume and self.frame % 5 == 0:
        # Mazda Stop and Go requires a RES button (or gas) press if the car stops more than 3 seconds
        # Send Resume button when planner wants car to move
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

    self.apply_torque_last = apply_torque

    # send HUD alerts
    if self.frame % 50 == 0:
      ldw = CC.hudControl.visualAlert == VisualAlert.ldw
      steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
      # TODO: find a way to silence audible warnings so we can add more hud alerts
      steer_required = steer_required and CS.hud_lkas_allowed_speed
      can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required))

    # send steering command
    if self.torque_interceptor:
      # Gen1 + Torque Interceptor: the TI (CAM_LKAS2, bus 1) is the primary actuator and gets apply_torque at all
      # speeds down to 0 mph. Below stock EPS LKAS speed (52 kph up / 45 kph down), keep CAM_LKAS (bus 0) at 0 so
      # crossing ~10 kph with AOL active does not latch the EPS 0x241 fault (byte 6 0x24) and factory camera
      # ERR_BIT_1/2; above stock EPS LKAS speed, smoothly ramp CAM_LKAS up to match apply_torque so EPS + TI steer
      # together. CAM_LKAS2 goes out first so panda safety (mazda.h) checks the TI command and bounds CAM_LKAS by it.
      eps_target = apply_torque if CS.hud_lkas_allowed_speed else 0
      eps_torque = _limit_ti_eps_torque(eps_target, self.eps_torque_last, apply_torque,
                                        self.params.STEER_DELTA_UP, self.params.STEER_DELTA_DOWN)
      self.eps_torque_last = eps_torque
      can_sends.append(mazdacan.create_ti_steering_control(self.packer, apply_torque))
      lkas_msg = mazdacan.create_steering_control(self.packer, self.CP, self.frame, eps_torque, CS.cam_lkas)
      can_sends.append(lkas_msg)
      if _projection is not None:
        _projection.emit('mazda.CAM_LKAS', eps_torque, CC.latActive, lkas_msg)
    else:
      can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                        self.frame, apply_torque, CS.cam_lkas))
      if _projection is not None:
        _projection.emit('mazda.CAM_LKAS', apply_torque, CC.latActive, can_sends[-1])

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends
