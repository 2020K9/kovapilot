from openpilot.kovapilot.config import setting_conditions
from openpilot.kovapilot.config.kova_params import WEB_ONLY_FIELDS, KovaParamsApplyPolicyError, KovaParamsRevisionConflict, bundled_setting

KEY = "cruise.openpilot_longitudinal"
PARAM = "AlphaLongitudinalEnabled"


class NativeLongitudinal:
  def __init__(self, params, capability, parked):
    self.params = params
    self.capability = capability
    self.parked = parked

  def setting(self):
    # the name, values and description are the definition's (kova_params.json, kova_settingsfix_1204); kept in the stock
    # Params AlphaLongitudinalEnabled (its storage), read and written here
    supported, applied = self.capability()
    requested = int(self.params.get_bool(PARAM))
    status = "unsupported" if supported is False else "available"
    item = bundled_setting(KEY)
    for field in WEB_ONLY_FIELDS:  # KOVA kova_kovaweb_1216: KovaLink's document stays as it was
      item.pop(field, None)
    item.update(value=requested, access="readWrite" if supported else "readOnly", availability=status, applyStatus=status)
    if supported:
      item["savePolicy"] = "parked"
      item["appliedValue"] = int(applied)
      item["applyState"] = "applied" if requested == int(applied) else "pendingRestart"
    else:
      item.pop("savePolicy", None)  # nothing to save on a car that cannot (as before)
      if supported is None:
        item["applyState"] = "awaitingStart"
    return item

  def save(self, value: int, expected_value: int) -> None:
    if not self.capability()[0]:
      raise KovaParamsApplyPolicyError("openpilot longitudinal control is unsupported")
    if not self.parked():
      raise KovaParamsApplyPolicyError("setting can only be changed when parked and disengaged")
    if int(self.params.get_bool(PARAM)) != expected_value:
      raise KovaParamsRevisionConflict("longitudinal preference changed")
    self.params.put_bool(PARAM, value == 1, block=True)


# What the dependency conditions and the openpilot longitudinal capability take from one CarParams, parsed once per
# CarParams with the session flags (apply_states.parse_car_params, kova_settingsapply2_1203 (바): one CarParams read per
# start instead of five per KovaLink document). The conditions are judged in one place since kova_settingsfix_1204
# (kovapilot/config/setting_conditions.py); these names stay for the gateway and its tests.
VehicleFacts = setting_conditions.CarFacts
vehicle_facts = setting_conditions.car_facts


def _vehicle_facts(params) -> VehicleFacts | None:
  # one CarParams read (none through apply_states.SessionParams), parsed once per CarParams
  from openpilot.kovapilot.gateway.apply_states import parse_car_params

  raw = params.get("CarParams")
  return parse_car_params(bytes(raw)).vehicle if raw is not None else None


def _longitudinal_state(release_branch: bool, facts: VehicleFacts | None) -> tuple[bool | None, bool, bool | None]:
  return setting_conditions.longitudinal_state(release_branch, facts)


def _vehicle_longitudinal_state(params) -> tuple[bool | None, bool, bool | None]:
  release_branch = params.get_bool("IsReleaseBranch")
  return _longitudinal_state(release_branch, _vehicle_facts(params))


def vehicle_capability(params) -> tuple[bool | None, bool]:
  if params.get_bool("IsReleaseBranch"):
    return False, False
  supported, applied, _ = _vehicle_longitudinal_state(params)
  return supported, applied


def vehicle_dependency_conditions(params) -> dict[str, str]:
  """The state of every condition of the definition (setting_conditions.condition_states) from this start's CarParams."""
  return setting_conditions.condition_states(_vehicle_facts(params), release_branch=params.get_bool("IsReleaseBranch"),
                                             longitudinal_saved=params.get_bool(PARAM),
                                             disengage_on_accelerator=params.get_bool("DisengageOnAccelerator"))
