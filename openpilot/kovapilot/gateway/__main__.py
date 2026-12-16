"""Run the KovaLink Gateway with optional authenticated Wi-Fi access."""

import argparse
import asyncio
import sys
import time
from functools import cache, partial
from pathlib import Path
from subprocess import SubprocessError

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.gateway import DEVICE_PACKAGES
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity


LOOPBACK_HOST = "127.0.0.1"
DEFAULT_PORT = 8082
# KOVA kova_cpufix_1203 (배치 C, janpoo 12/03 08:13): core 7 at normal priority, under modeld (FIFO 54) there;
# its threads and the processes it starts follow
GATEWAY_CORE = 7


@cache
def vpn_device_info() -> dict:
  from openpilot.common.version import get_build_metadata

  metadata = get_build_metadata()
  return {"branch": metadata.channel, "version": metadata.openpilot.version, "commit": metadata.openpilot.git_commit}


def main() -> None:
  set_core_affinity([GATEWAY_CORE])
  parser = argparse.ArgumentParser(description="KovaLink gateway")
  parser.add_argument("--port", type=int, default=DEFAULT_PORT)
  args = parser.parse_args()
  if not 1 <= args.port <= 65535:
    parser.error("port must be between 1 and 65535")

  if not PC and DEVICE_PACKAGES.is_dir():
    sys.path.insert(0, str(DEVICE_PACKAGES))

  from aiohttp import web

  from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
  from openpilot.kovapilot.gateway import link_switch
  from openpilot.kovapilot.gateway.app import create_app
  from openpilot.kovapilot.gateway.apply_states import SessionCarParams, SessionParams
  from openpilot.kovapilot.gateway.auto_update import AutoUpdate, link_change_allowed, staged_update
  from openpilot.kovapilot.gateway.camera import CameraSignaling
  from openpilot.kovapilot.gateway.device_restart import REBOOT_KEY, DeviceRestart, restart_allowed
  from openpilot.kovapilot.gateway.git_maintenance import GitRepository
  from openpilot.kovapilot.gateway.lab_access import LabAccess
  from openpilot.kovapilot.gateway.lan import LOOPBACK_GUARD_KEY, TAILNET_KEY, TAILNET_PORT, WIFI_INTERFACE, load_lan_config, serve_lan
  from openpilot.kovapilot.gateway.native_longitudinal import NativeLongitudinal, vehicle_capability, vehicle_dependency_conditions
  from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing, show_pairing_code
  from openpilot.kovapilot.gateway.tailscale import Tailscale
  from openpilot.kovapilot.gateway.tailscale_install import choose_directory, install as install_tailscale
  from openpilot.kovapilot.gateway.telemetry import CerealTelemetry
  from openpilot.kovapilot.gateway.vehicle_info import DrivingModelName, vehicle_info as build_vehicle_info
  from openpilot.kovapilot.gateway.models_api import ModelV2Feed
  from openpilot.kovapilot.models.model_service import FrameCounter, ModelService

  settings_params = Params()
  device_state_params = Params()
  store = KovaParamsStore(ParamsKovaParamsBackend(settings_params))
  lan = None
  provisioned = Path(Paths.persist_root()) / "kova" / "gateway"
  try:
    if PC or provisioned.exists() or provisioned.is_symlink():
      lan = load_lan_config(provisioned)
    else:
      lan = load_lan_config(prepare_tls_identity(), require_token=False)
  except (OSError, ValueError, SubprocessError):
    cloudlog.warning("KovaLink Gateway Wi-Fi disabled: invalid TLS or credential configuration")
  telemetry = CerealTelemetry()
  def is_offroad() -> bool:
    return device_state_params.get_bool("IsOffroad")

  def parked_or_offroad() -> bool:
    # Many installs power the comma down with the ignition, so changes from
    # KovaLink also work stopped in Park with openpilot disengaged.
    return is_offroad() or telemetry.is_parked_and_disengaged()

  def link_updater_idle() -> bool:
    # No vehicle condition and no wait for a staged overlay update: a change
    # from KovaLink runs in place and the overlay update is skipped after it
    # (janpoo6427 2026-11-30). With automatic updates off it still runs
    # (janpoo6427 2026-12-01, auto_update.link_change_allowed).
    return link_change_allowed(device_state_params, pc=PC)

  auto_update = AutoUpdate(device_state_params, staged=lambda: staged_update(
    device_state_params, pin=partial(link_switch.read_pin, BASEDIR), running=lambda: link_switch.checkout(BASEDIR)[0]))

  def vehicle_info() -> dict:
    model_v2 = telemetry.model_v2()
    return build_vehicle_info(device_state_params, model_v2, offroad=is_offroad(), now_ns=time.monotonic_ns())

  # the running model's name in every telemetry frame (and /v1/vpn/device), kova_modelname_1202
  telemetry.driving_model = DrivingModelName(device_state_params, telemetry.last_model_v2, is_offroad)

  # eGPU model choice (kova_modelsel_impl_1202): downloads offroad, judges the next ignition, state in /data/kova_models
  model_counter = FrameCounter()
  model_feed = ModelV2Feed(model_counter)
  models = None
  try:
    models = ModelService(device_state_params, offroad=is_offroad, parked=parked_or_offroad, device_state=model_feed.device_state,
                          counter=model_counter, commit=lambda: vpn_device_info().get("commit"))
  except Exception:
    cloudlog.exception("KovaLink Gateway models unavailable")
  else:
    model_feed.start()
    models.start()

  owner_pairing = None
  if not PC and lan is not None and lan[0].token_digest is None:
    from openpilot.cereal.messaging import SubMaster
    from openpilot.kovapilot.gateway.pairing_stop import SERVICES, PairingStop
    pairing_stop = PairingStop(is_offroad, SubMaster(list(SERVICES)))
    # Invalidate a leftover device alert after an unclean Gateway restart.
    show_pairing_code(device_state_params, None)
    owner_pairing = OwnerPairing(lan[0], pairing_stop, partial(show_pairing_code, device_state_params, local_deadline=True))
  # this start's CarParams, read once per start (gateway/apply_states.py): when a saved value takes effect, the dependency
  # conditions and the openpilot longitudinal capability all take them from there (kova_settingsapply2_1203 (바))
  session_car_params = SessionCarParams(lambda: device_state_params.get("CarParams"))
  vehicle_params = SessionParams(device_state_params, session_car_params, is_offroad)
  native_longitudinal = NativeLongitudinal(device_state_params, partial(vehicle_capability, vehicle_params),
                                           telemetry.is_parked_and_disengaged)
  # KOVA kova_kovaweb_1216: kept by name for kovaweb too (restart button, lab access key)
  device_restart = DeviceRestart(partial(restart_allowed, PC), lambda: device_state_params.put_bool(REBOOT_KEY, True, block=True))
  lab_access = LabAccess(Params(), parked_or_offroad)
  # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1] (D10 A): KovaLink's read-only token for a code made on kovaweb (automatic Wi-Fi only)
  from openpilot.kovapilot.gateway.app_link import AppLink
  app_link = AppLink(lan[0]) if lan is not None and lan[0].token_digest is None else None
  app = create_app(
    store, is_offroad,
    parked_provider=telemetry.is_parked_and_disengaged, applied_cruise_provider=telemetry.applied_cruise_sync,
    applied_curve_provider=telemetry.applied_curve_slowdown,
    applied_nav_turn_provider=telemetry.applied_nav_turn_slowdown,
    dependency_conditions=partial(vehicle_dependency_conditions, vehicle_params),
    telemetry=telemetry, camera=CameraSignaling(device_state_params),
    native_longitudinal=native_longitudinal,
    git=GitRepository(BASEDIR, lambda: device_state_params.get("UpdaterState"),
                      maintenance_state=partial(link_switch.current_state, BASEDIR),
                      # Any vehicle state (janpoo6427 2026-11-30); the app asks
                      # to restart only in Park or offroad.
                      apply_allowed=link_updater_idle, parked=parked_or_offroad,
                      enqueue=partial(link_switch.spawn, BASEDIR), pin=partial(link_switch.read_pin, BASEDIR),
                      auto_update=auto_update.enabled, staged_update=auto_update.staged),
    lan_access=lan[0] if lan else None,
    restart=device_restart,
    owner_pairing=owner_pairing, vehicle_info=vehicle_info, auto_update=auto_update, models=models,
    session_car_params=session_car_params,
    # KovaLink's lab access key (kova_labkey_1204): the same condition as the VPN registration below
    lab_access=lab_access,
    app_link=app_link,
  )
  if owner_pairing is not None:
    from openpilot.kovapilot.gateway.app import PAIR_STATE_KEY, watch_pairing
    app.cleanup_ctx.append(partial(watch_pairing, pairing=owner_pairing, state=pairing_stop))
    app[PAIR_STATE_KEY] = pairing_stop
  if not PC and lan is not None:
    tailscale_directory = choose_directory(provisioned.parent / "tailscale", DEVICE_PACKAGES.parent.parent / "tailscale")
    tailscale = Tailscale(tailscale_directory, lan[0], parked_or_offroad, telemetry, vpn_device_info,
                          installer=partial(install_tailscale, tailscale_directory, DEVICE_PACKAGES.parent))
    tailscale.attach(app)
    # The owner's phone over the VPN: TLS on 127.0.0.1:TAILNET_PORT, and the
    # plain loopback API refuses what tailscaled forwards.
    app[TAILNET_KEY] = TAILNET_PORT
    app[LOOPBACK_GUARD_KEY] = tailscale.from_daemon
  if lan is None:
    web.run_app(app, host=LOOPBACK_HOST, port=args.port, access_log=None)
  else:
    # KOVA kova_kovaweb_1216 (janpoo 12/16 09:01): kovaweb, the comma settings web page (gateway/kovaweb/), its own TLS port on
    # the Wi-Fi address; the parts are added below. KOVA: kovaweb — 기기 바꾸기는 이 웹에서.
    from openpilot.kovapilot.gateway.kovaweb.app import WEB_PORT, create_web_app, session_file
    from openpilot.kovapilot.gateway.kovaweb.sessions import WebSessions
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A3]: the web sessions take the security generation of the KovaLink tokens (one file
    # next to the owner registry) - a recovery moves it on for both at once
    web_sessions = WebSessions(session_file(lan[0].owner_file.parent if lan[0].owner_file is not None else None),
                               generation=lan[0].generation)
    web_parts: list = []
    # owner registration with the comma-screen code (kovaweb/pairing.py): add, or recovery (every old owner and session ends)
    from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
    web_parts.append(owner_part(owner_pairing, pairing_stop if owner_pairing is not None else None, lan[0].registry))
    # device settings, any vehicle state: immediate or reserved for the next boot (kovaweb/settings.py, [전달 ①])
    from openpilot.kovapilot.gateway.kovaweb.settings import settings_part
    web_parts.append(settings_part(store, native=native_longitudinal, auto_update=auto_update))
    # Git: a picked origin version prepared outside the running folder, for the next boot (kovaweb/git.py, git_stage.py, [전달 ③])
    from openpilot.kovapilot.gateway.kovaweb.git import git_part
    web_parts.append(git_part(BASEDIR))
    # VPN, lab access key and Wi-Fi (read), at any vehicle state (kovaweb/network.py); restart with a confirmation (kovaweb/device.py)
    from openpilot.kovapilot.gateway.kovaweb.device import device_part
    from openpilot.kovapilot.gateway.kovaweb.network import network_part
    web_parts.append(network_part(tailscale=tailscale if not PC else None, lab=lab_access))
    # '앱 연결': the one-time code for KovaLink's read-only token, and ending every app connection (kovaweb/app_link.py)
    from openpilot.kovapilot.gateway.kovaweb.app_link import app_link_part
    web_parts.append(app_link_part(app_link))
    web_parts.append(device_part(device_restart))
    # the eGPU model choice, KovaLink reads it only now (kovaweb/models.py)
    from openpilot.kovapilot.gateway.kovaweb.models import models_part
    web_parts.append(models_part(models))
    # KOVA kova_kovaweb_1216_webfix W2 (janpoo 12/17 01:03): with the VPN on, kovaweb also at <tailnet IPv4>:WEB_PORT - the
    # connections tailscaled hands to 127.0.0.1:WEB_PORT, tailscaled's own only (kovaweb/vpn.py). KOVA: VPN 주소로도 kovaweb.
    web_vpn = None
    if not PC:
      from openpilot.kovapilot.gateway.kovaweb.vpn import VpnPath
      web_vpn = VpnPath(tailscale)
    web_app = create_web_app(lan[0], web_sessions, parts=web_parts,
                             device=lambda: {"offroad": is_offroad(), "parked": telemetry.is_parked_and_disengaged()}, vpn=web_vpn)
    advertise = None
    if not PC:
      try:
        from openpilot.kovapilot.gateway.discovery import advertise_gateway
      except ImportError:
        cloudlog.warning("KovaLink Gateway DNS-SD unavailable")
      else:
        advertise = partial(
          advertise_gateway, WIFI_INTERFACE, args.port, lambda: cloudlog.warning("KovaLink Gateway DNS-SD unavailable")
        )
    asyncio.run(serve_lan(
      app, args.port, lan[1], lambda: cloudlog.warning("KovaLink Gateway Wi-Fi bind failed"), advertise=advertise,
      web_app=web_app, web_port=WEB_PORT, web_vpn=web_vpn,
    ))


if __name__ == "__main__":
  main()
