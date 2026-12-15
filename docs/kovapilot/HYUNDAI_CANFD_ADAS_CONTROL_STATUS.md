# Hyundai CAN-FD ADAS-harness angle and longitudinal control

Status: canonical implementation branch, default off, vehicle actuation NO-GO.

## Program scope

The target is openpilot engagement plus lateral and longitudinal control on Hyundai CAN-FD platforms that use angle steering and an ADAS-harness connection. IONIQ 9 is the first car with recorded evidence. Since 2026-11-27 the capability is chosen from the messages a car sends, the same for every Hyundai CAN-FD car, not from the platform name or firmware versions.

## Canonical branch

- kovapilot: `feature/hyundai-canfd-adas-control`
- owning opendbc: `feature/hyundai-canfd-adas-control@9c88c8f3`
- base kovapilot master: `6105e1e1d`

This branch supersedes the implementation branches `feature/ioniq9-port`, `feature/ioniq9-active-control`, `feature/ioniq9-angle-o4`, and the temporary local ADAS-long profile branch. The angle-o4 implementation is retained only as comparison evidence; its alternative controller/safety code is not merged into the canonical runtime.

## Selection contract

Runtime behavior is selected from typed capability and passive bus-role/address/DLC evidence (opendbc `CANFD_ANGLE_STEERING_PROFILE` and `CANFD_ANGLE_LONGITUDINAL_PROFILE`), the same for every Hyundai CAN-FD car. Firmware versions are not matched (removed 2026-11-27). A vehicle-name branch or the presence of `0xCB` alone never authorizes output.

If the message evidence is absent or different, the car takes the regular CAN-FD torque steering path (before 2026-11-27 the single angle platform selected `dashcamOnly + SafetyModel.noOutput` instead). Carrot and Sunny remain wire-behavior and test-structure references, not safety authorities. Carrot safety relaxations are not included.

The Hyundai feature branch and the `master-jh` device development branch pin the reviewed opendbc build with lateral staging enabled. The shared `master` pins the disabled build. A non-release build and the angle steering message evidence remain mandatory. With staging off or on release builds, an angle steering car selects `dashcamOnly + noOutput`.

On a supported profile, `card` sets `ControlsReady` after controls initialize through its normal path. The setting reflects initialization and never enables engagement by itself. The staged profile uses stock ACC and carries no LONG safety permission.

## Lateral staging

The lateral path sends only `LFA_ALT 0xCB`, ECAN bus 0, DLC 24, nominal 100 Hz. It preserves the stock camera FCA/ESA payload and replaces only counter, angle state, requested angle, gain, and checksum.

The panda contract checks exact address/bus/DLC, stock payload, CRC, counter, frequency, forwarding/relay state, driver torque, MDPS angle/fault state, measured error, active state/gain, and angle/rate limits. The initial validated profile bounds active control inside ±60 degrees; inactive output follows measured angle with zero authority.

The bursty HDA2 blind-spot frame is decoded without making the full powertrain parser invalid while it is quiet.

## Longitudinal staging

Longitudinal remains behind `ENABLE_CANFD_LONGITUDINAL_STAGING = False`. Enabling it requires a source change and new build; no Param or KovaLink setting can enable it.

Even with the source flag changed, activation additionally requires the development opt-in and the `CANFD_LONGITUDINAL_CANDIDATE` message evidence (a KOVA flag in `CarParams.kovaFlags`, `HyundaiKovaFlags`, since kova_adrvonly2_1210). The initial profile describes an ADAS physical harness with stock SCC on CAM and replacement SCC on ECAN, without ECU disable or diagnostic traffic.

The staged controller output is limited to:

- `0xCB`, ECAN, DLC 24, 100 Hz
- `SCC_CONTROL 0x1A0`, ECAN, DLC 32, 50 Hz

The `0x1A0` generator starts its counter after the observed stock counter, regenerates CRC, and changes only the explicit longitudinal actuation allowlist. All other DBC-defined object, warning, fault, and reserved fields come from the live stock CAM template. Loss of the 50 Hz stock template invalidates the camera parser.

No `0x12A`, CCNC/TCS synthesis, ADRV/FCA warning synthesis, tester-present, communication-control, radar disable, or ADAS disable is added.

## Verification

- Hyundai interface/controller plus CAN-FD safety: `1098 passed, 310 skipped, 742 subtests passed`
- Ruff: passed
- `git diff --check`: passed
- full macOS SCons build: 100% passed, including model/warp generation, longitudinal MPC, replay/Cabana tools, and panda firmware

The public LFS download was run with implicit Hugging Face token use disabled and verified each object against the repository pointer size and SHA-256.

## Offline shadow boundary

The MacBook workspace currently has no local full route for the initial vehicle profile. Unit/contract shadow generation is covered, but route-level stock-versus-generated `0x1A0` diff and AEB/FCW event replay cannot be claimed until a private full rlog is made available locally. Raw route data, identifiers, location, and video stay outside Git and Vault.

## Remaining blockers

- MDPS firmware identity
- dashboard DTC after the canonical build
- physical SET/RES/CANCEL and driver override transitions
- cold-start and ignition/sleep repetition
- end-to-end AEB/FCW and emergency-steering preservation
- parked/offroad device validation and subsequent closed-area approval

The successful local build and tests do not authorize device installation, panda flashing, sendcan, or vehicle actuation.

## CAN: radar rewired to the camera bus (Kia Sorento UM, kova_sorentolongimpl_1207)

- janpoo 2026-12-07 12:59:21 / 14:04:50 '1. A 2. A 3. A' / 15:11:13 '나'. Only CAN cars comma keeps from longitudinal (`UNSUPPORTED_LONGITUDINAL`, not `LEGACY`) whose radar AEB comes in FCA11 (`USE_FCA`); the selection is by flags and messages, never by the car name.
- kovapilot checks the wiring at every start (`kovapilot/vehicle/radar_scc_check.py`): in the first 10 s after panda took the car safety mode, SCC11/SCC12 at least 40 Hz on bus 2 and under 1 Hz on bus 0 with FCA11 at least 40 Hz on bus 2 = rewired, the reverse = stock, anything else keeps the kept result (`KovaRadarSccCheck`).
- From the next start a rewired car takes comma's camera SCC path (opendbc `hyundai/radar_scc_moved.py`: `CAMERA_SCC`, panda safety param 8, stock FCA11/FCA12 forwarded, no radar disable) and offers openpilot longitudinal; the existing setting turns it on. No panda change: the automatic cruise stays unsupported on CAN until the first logs of a rewired car (KovaLink shows it).
- With openpilot longitudinal, SCC11 or FCA11 on bus 2 missing for more than 0.5 s is a cruise fault (accFaulted). The first drive after the rewiring is with longitudinal off, to check the logs. Not verified on a car.
- CAN 차 레이더를 카메라 버스로 옮긴 쏘렌토: 시동마다 10초 확인 → 다음 시동부터 카메라 SCC 길 + openpilot 종방향 내놓음(켜기는 기존 설정), 레이더 신호가 0.5초 넘게 없으면 크루즈 고장, 판다 고침 0, 자동 크루즈는 첫 기록 뒤. 차량 미검증.
