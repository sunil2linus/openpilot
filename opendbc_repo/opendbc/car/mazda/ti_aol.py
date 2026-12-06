"""Always On Lateral for a Gen1 Mazda with a MoreTorque Torque Interceptor (TI).

7.0's stock Mazda AOL (stock_aol.py) admits only the 2022 CX-5 / 2021 CX-9 with safety param 0. A TI car always has
the TI bit in its safety param, so it was excluded on purpose (mazda.h turns all TX off for AOL with any other param).
This profile is the same panda policy (opendbc/safety/modes/mazda_stock_aol.h) with three TI rules, selected by the
panda safety param bit MazdaSafetyFlags.TI_AOL (mazda.h MAZDA_PARAM_TI_AOL):

* neither the EPS's LKAS_BLOCK nor the factory camera's ERR_BIT_1 blocks or clears TI AOL (below ~45 km/h the EPS
  blocks stock LKAS and the Gen1 camera routinely raises ERR_BIT_1 on TI cars while the TI keeps steering, as in
  carstate.py and mazda-frogpilot-dev; both messages must still arrive fresh);
* openpilot always sends CAM_LKAS / CAM_LKAS2 and the HUD (the TI TX table), nothing from the camera is forwarded.

The bit is added at car start by card (AolVehiclePolicy.safety_param_addition, with alternative experience 32) only when
the Always On Lateral setting is on and the car qualifies here; so it takes effect at the next drive.

Unmarked (before card adds AOL): alternative experience 0, safety param TI (+ optional Stage 3 bits).
Marked (after): alternative experience 32, safety param TI | TI_AOL (+ the same optional bits). Nothing else qualifies.
"""
from opendbc.car import structs
from opendbc.car.mazda.torque_interceptor import TI_CARS
from opendbc.car.mazda.values import MazdaFlags, MazdaSafetyFlags

TI_FLAGS = int(MazdaFlags.GEN1 | MazdaFlags.TORQUE_INTERCEPTOR)
OPTIONAL_BITS = int(MazdaSafetyFlags.AUTO_RESUME | MazdaSafetyFlags.TI_STEER_700)
UNMARKED_BASE = int(MazdaSafetyFlags.TORQUE_INTERCEPTOR)
MARKED_BASE = int(MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.TI_AOL)
ADDITION = int(MazdaSafetyFlags.TI_AOL)
_MANUAL_TRANSMISSION = structs.CarParams.TransmissionType.manual
_MAZDA_SAFETY_MODEL = structs.CarParams.SafetyModel.mazda


def param_qualified(param: int, alternative_experience: int, *, marked_only: bool = False) -> bool:
  base = int(param) & ~OPTIONAL_BITS
  if int(alternative_experience) == 32:
    return base == MARKED_BASE
  return not marked_only and int(alternative_experience) == 0 and base == UNMARKED_BASE


def native_param(param: int) -> bool:
  """The safety params the panda runs this profile with (mazda.h mazda_ti_aol_param), alternative experience 32."""
  return 0 <= int(param) <= 0xFFFF and (int(param) & ~OPTIONAL_BITS) == MARKED_BASE


def qualified(cp, *, marked_only=False):
  # The fingerprint may be fixed (the owner's car is chosen in settings): every TI_CARS platform is Gen1 with the same
  # DBC and the same panda safety, and the panda reads every AOL condition from CAN itself.
  try:
    if cp.brand != "mazda" or cp.carFingerprint not in TI_CARS or int(cp.flags) != TI_FLAGS:
      return False
    if cp.passive or cp.notCar or cp.dashcamOnly or not cp.pcmCruise or cp.openpilotLongitudinalControl:
      return False
    if cp.transmissionType == _MANUAL_TRANSMISSION:
      return False
    cfgs = cp.safetyConfigs
    if len(cfgs) != 1:
      return False
    cfg = cfgs[0]
    return bool(cfg.safetyModel == _MAZDA_SAFETY_MODEL and
                param_qualified(int(cfg.safetyParam), int(cp.alternativeExperience), marked_only=marked_only))
  except (AttributeError, TypeError, ValueError, IndexError, OverflowError):
    return False
