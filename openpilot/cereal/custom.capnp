using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our selfdriveState fields (were SelfdriveState @14~18), sent by selfdrived just before selfdriveState
# (Event kovaSelfdriveState @107). KOVA: 우리 selfdriveState 칸 — selfdriveState 바로 앞에 보냄.
struct KovaSelfdriveState @0x81c2f05a394cf4af {
  # KOVA always-on lateral (steering.always_on): engaged once requested, active while it may steer
  alwaysOnLateralEngaged @0 :Bool;
  alwaysOnLateralActive @1 :Bool;
  # KOVA: the driver turned the steering off with the LFA button, also while cruise is engaged (cruise then drives without
  # steering), until the next LFA press (janpoo 11/29 22:06)
  alwaysOnLateralDriverOff @2 :Bool;
  # KOVA: comma is getting ready after ignition, until it can engage (kovapilot bridges/auto_engage_runtime.py
  # CommaStartUp, janpoo 11/30 08:45); the link shows it
  kovaPreparing @3 :Bool;
  # KOVA distance button levels: 3, or 4 once the car reported its own cruise gap level 4 (carState.pcmCruiseGap)
  personalityLevels @4 :UInt8;
}

# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our modelV2.meta fields (were ModelDataV2.MetaData @10~18), sent by modeld just before modelV2 (Event
# kovaModelMeta @108). KOVA: 우리 modelV2.meta 칸 — modelV2 바로 앞에 보냄.
struct KovaModelMeta @0xaedffd8f31e7b55d {
  kovaAutoLaneChange @0 :KovaAutoLaneChange;
  kovaLaneChangeBlocked @1 :Bool;  # KOVA: the side radar blocks this lane change (preLaneChange), laneChangeBlocked alert
  # KOVA: a lane change to that side would be allowed now (cluster lane line and lane change icon, kovapilot/hud/lane_display.py)
  kovaLaneChangeAvailableLeft @2 :Bool;
  kovaLaneChangeAvailableRight @3 :Bool;
  # KOVA: openpilot lights the turn signal on that side (steering.auto_blinker); controlsd passes it in CarControl
  kovaTurnSignal @4 :KovaTurnSignal;
  # KOVA steering.lane_centering: its state and the lateral acceleration it adds to desiredCurvature (m/s^2, + right)
  kovaLaneCentering @5 :KovaLaneCentering;
  kovaLaneCenteringAccel @6 :Float32;
  # KOVA steering.lane_camera_nav_edge (kovapilot/vision/lane_camera.py rule R, kova_laneguardfix_1203): the automatic
  # lane change met the navigation outermost-lane block of the blinker side this frame while rule R held there
  kovaLaneCameraRelease @7 :KovaLaneCameraRelease;
  # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A', 글 1580904340313481348): openpilot does not take the wheel back
  # after the driver ended a lane change against it during the Tesla steering pause, until the model ends that lane change
  # (kovapilot AutoLaneChange.steer_hold); controlsd passes it in CarControl.kovaSteerHold. False on every other car.
  # KOVA kova_teslasoftovimpl_1211 4차: 붙듦(② 뒤 모델이 차선 변경을 끝낼 때까지 다시 안 잡음) — 다른 차는 늘 거짓.
  kovaSteerHold @8 :Bool;
}

# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our longitudinalPlan fields (were LongitudinalPlan @41~44), sent by plannerd just before longitudinalPlan
# (Event kovaLongitudinalPlan @109). KOVA: 우리 longitudinalPlan 칸 — longitudinalPlan 바로 앞에 보냄.
struct KovaLongitudinalPlan @0xf35cc4560bbf6ec2 {
  # KOVA kova_stopaeb2_1206 (janpoo 12/05 23:49:19, E1): braking for a standing or slow lead that the stock camera SCC object and
  # the driving model both see and that needs 2.5 m/s^2 or more to stop 2 m before it (kovapilot/longitudinal/stopped_scc_lead.py):
  # fcw is set and ACCEL_MIN is a candidate; controlsd sets carControl.kovaStoppedLeadBrake with longActive
  kovaStoppedLeadBrake @0 :Bool;
  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): standing behind a lead that left (3 m beyond where it stood, 1 m/s,
  # 0.25 s) while the model says stop (kovapilot/longitudinal/launch_profile.py LeadGoState): 0 none, 1 the model path 10 s ahead does
  # not go, the alert only, 2 following the lead off without the model candidate (also while it comes back over 0.5 s); selfdrived
  # alerts once as it changes to 1 or 2. KOVA: 0 없음·1 앞차 출발 알림만·2 앞차 따라 출발 중(되돌림 포함).
  kovaLeadGo @1 :UInt8;
  # KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.제한 기간 동안 화면에 B로 표시', 09:13:08 '3. A'): while a deceleration
  # target or the road speed limit holds the comma target under the set speed (kovapilot/longitudinal/limit_display.py): that
  # target, whole km/h (0 none), and its reason: 0 none, 1 speed camera, 2 section, 3 speed bump, 4 road limit, 5 curve,
  # 6 navigation turn. Only the comma screen reads them (kovapilot/display/limit_hud.py). KOVA: 제한 동안 콤마 화면 목표·까닭.
  # kova_limitexactimpl_1214: for a speed camera, section or speed bump the cluster number (the cap / the set speed's wheel / cluster
  # ratio, as the set speed on the screen); a curve or navigation turn the wheel speed as before. KOVA: 카메라·구간·방지턱은 계기판 숫자.
  kovaLimitTargetKph @2 :UInt8;
  kovaLimitReason @3 :UInt8;
}

# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our driver monitoring off reason (was DriverMonitoringState @18 and its enum), sent by dmonitoringd just before
# driverMonitoringState (Event kovaDriverMonitoring @110). KOVA: 감시 꺼짐 까닭 — driverMonitoringState 바로 앞에 보냄.
struct KovaDriverMonitoring @0xda96579883444c35 {
  disableReason @0 :DisableReason;

  enum DisableReason {
    none @0;
    session @1;
    buildConfig @2;
  }
}

# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): the speed cameras, speed bumps and road limits of navcamd (was Event kovaCameraEvents @154, a list) in the
# reserved struct the event points to (Event kovaCameraEvents @111). KOVA: navcamd 카메라·방지턱·도로 제한 — 목록은 events 칸.
struct KovaCameraEvents @0x80ae746ee2596b11 {
  events @0 :List(KovaCameraEvent);
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}

# KOVA kova_up10_1215 3부 (janpoo 12/16 07:04 'addon 처럼'): our own types, moved here from log.capnp with the same text — the
# fields that use them stay where they were (log.capnp Custom.<name>), so the bytes and old logs are as before.
# KOVA: 우리 새 타입(줄 꼴 그대로) — 쓰는 칸 번호는 log.capnp 그대로.

# KOVA automatic lane change (kovapilot/lateral/auto_lane_change.py), for alerts
enum KovaAutoLaneChange {
  none @0;       # off, or the driver has to nudge the wheel
  pending @1;    # starts by itself after the blinker delay
  waiting @2;    # waits for the side lane (blind spot cleared just now, lane not seen yet)
  returning @3;  # canceled before crossing, steering back to the original lane
  edgeLane @4;   # navigation reports the leftmost / rightmost lane: no automatic start towards that side
  # KOVA kova_lcsettle_1204: crossed, steering to the centre of the new lane (kovapilot/lateral/auto_lane_change.py)
  settlePath @5;        # the model path 4 s ahead is past the far line of the new lane (normal row)
  settlePathUrgent @6;  # the same, urgent row (the normal plan comes within 0.5 m of the far line)
  settlePast @7;        # the car is more than 0.5 m past the new lane centre and still moving on (normal row)
  settlePastUrgent @8;  # the same, urgent row
  settleLate @9;        # the lane change started within 0.4 m of the line: from the crossing (urgent row)
}

# KOVA lane centering (steering.lane_centering, kovapilot/lateral/lane_centering.py)
enum KovaLaneCentering {
  off @0;     # setting off
  idle @1;    # nothing added: a condition is not met
  active @2;  # the correction acts (also while ramping in)
  fading @3;  # a condition ended, the correction ramps out
}

# KOVA automatic turn signal (steering.auto_blinker, kovapilot/navigation/nav_blinker.py): the side openpilot lights
enum KovaTurnSignal {
  none @0;
  left @1;
  right @2;
  # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal on that side (the one-touch hold
  # or its lane change) on a 0x1EA hold session (kova_adrvonly2_1210: no switch, the cars whose start fingerprint shows the
  # camera ADRV_0x1ea): controlsd lights that side and marks it the driver's
  # (CarControl.kovaTurnSignalHold), the car holds it by the camera ADRV_0x1ea instead of SPAS where the panda flag is set.
  # KOVA kova_adrvhold2_1209: 운전자 깜빡이(원터치 유지·그 차선 변경)를 0x1EA 로 — kova_adrvonly2_1210: 0x1EA 유지 세션에서만(스위치 없음).
  leftHold @3;
  rightHold @4;
}

# KOVA lane line camera at the navigation outermost-lane block (steering.lane_camera_nav_edge, modelV2.meta)
enum KovaLaneCameraRelease {
  none @0;          # no navigation outermost-lane block with rule R this frame (or the setting is 0)
  released @1;      # 2 record and release: rule R held on the blinker side and lifted the block (nav_edge) this frame
  wouldRelease @2;  # 1 record only: rule R held there and would have lifted it; the block stayed (edgeLane)
}

# Internal input from a local navigation adapter. Adapters establish road,
# direction and camera identity before declaring a single point verified.
struct KovaCameraEvent {
  source @0 :Text;
  session @1 :Text;
  eventId @2 :Text;
  sequence @3 :UInt64;
  observedMonoTime @4 :UInt64;  # original local monotonic reception, nanoseconds
  state @5 :State;
  roadMatch @6 :Bool;
  verifiedSinglePoint @7 :Bool;
  distanceM @8 :Float32;
  targetMps @9 :Float32;

  enum State {
    unknown @0;
    present @1;
    clear @2;
    passed @3;
  }
}

# Turn-by-turn guidance of a local navigation app (kovapilot/navigation/navcamd.py), for
# KovaLink and the navigation turn signal. Values come from the app; nothing is estimated
# except the current guide distance, which follows wheel distance between reports.
# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): the reserved struct of Event kovaNavigation @112 (was @155): CustomReserved5 renamed, its ID kept.
struct KovaNavigation @0xa5cd762cd951a455 {
  source @0 :Source;
  appVersion @1 :Text;
  lastReceivedMonoTime @2 :UInt64;  # last packet from the app, nanoseconds; 0 never
  guidanceActive @3 :Bool;
  offRoute @4 :Bool;
  current @5 :Guide;
  next @6 :Guide;  # distanceM counts from the current guide point
  roadLimitKph @7 :UInt16;  # 0 unknown
  routeValid @8 :Bool;
  remainingDistanceM @9 :UInt32;
  remainingTimeS @10 :UInt32;
  vehicleNaviValid @11 :Bool;  # the car navigation reported road info (speed limit or camera) within the last second
  # lane_current of the app within 2 s: lanes on the road and the car's lane (1 the leftmost, carrot lane strip); 0 unknown
  laneValid @12 :Bool;
  laneCount @13 :UInt8;
  currentLane @14 :UInt8;
  # traffic_signal / crossroad of the app within 4 s while visible, m, counted down with the wheel distance since the report;
  # -1 none. Recorded only (janpoo 2026-12-02 12:37 A): no control reads them yet.
  trafficSignalDistanceM @15 :Float32 = -1.0;
  crossroadDistanceM @16 :Float32 = -1.0;
  # The lane picture of the same lane_current value (carrot_navi_api.md 5.2 Lane), set with laneValid and only while each of
  # its available[], turn_info[] and etc_info[] has laneCount values in the Int16 range carrot keeps (carrot_navi_cereal
  # _int16_list); empty lists, -1 and false otherwise. One value per lane, left to right (carrot draws index 0 at the left),
  # as the app sent them (kova_navlanefix_1203, janpoo 2026-12-03 21:57). The gateway sends KovaLink laneGuidance from
  # laneTurnInfo and laneAvailable; it sends no lane as the car's lane.
  laneAvailable @17 :List(Int16);  # > 0: a recommended lane (carrot cluster_renderer and overlay.js draw it so)
  # arrow bits (TMAP SDK LaneTurnType): 1 U-turn, 2 left, 4 left side, 8 straight, 16 right side, 32 right; that the app
  # sends these bits is from the TMAP SDK, not checked against a drive log
  laneTurnInfo @18 :List(Int16);
  # other info bits (TMAP SDK LaneEtcType): 1 left pocket, 2 right pocket, 4 overpass, 8 underpass, 16 rotary, 32 P-turn,
  # 64 bus, 0x80 suggested lane; not checked against a drive log either
  laneEtcInfo @19 :List(Int16);
  laneDistanceM @20 :Int32 = -1;  # distance_m of the value: m to the lane guide point as reported, not counted down; -1 none
  laneVisible @21 :Bool;  # visible of the value: the app shows the lane guide
  # The road speed limit navcamd follows (navcamd.road_limit_choice): the v2 app while it reports, else the car navigation
  # while no app is connected, kph rounded (a mph car navigation limit converted; its mph number survives the rounding); 0 none.
  # The road speed limit profile and the road speed limit sync in card (kova_limitsync_1203) follow this value. UInt8 (the
  # limits are 10-200) fits the free bits of the data section, so a message without it keeps its logged bytes.
  selectedRoadLimitKph @22 :UInt8;
  # KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '1. A 2.B 3. B 4.A 5.A 6.A 7.B 좋아'): the section speed enforcement zone
  # average (kovapilot/navigation/section_average.py), stage 1 = counted, shown and recorded only (applied false, no event, no control);
  # not active outside a zone. KOVA: 구간단속 평균 — 1단계 셈·표시·기록만(차 움직임 바뀜 0), 구간 밖은 active false.
  sectionAverage @23 :SectionAverage;
  # KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:49:36 '3. 더함'): the speed the app (TMAP) reports now, km/h as sent - the v2 speed
  # item's current_kph, else the legacy UDP 7706 nPosSpeed (carrot_navi_api.md 5.2, carrot_serv) - recorded only, nothing reads it
  # (no control, no screen); -1 none. The Float32 takes the free half word of the data section, so a message without it keeps
  # its logged bytes. KOVA: 앱(TMAP)이 보낸 지금 속도 — 기록만(제어·화면 0), -1 없음.
  appSpeedKph @24 :Float32 = -1.0;
  # KOVA kova_navfill_1215 (janpoo 12/15 16:49:01 '준비는 모두 해두고 값이 없으면 안쓰면 되잖아?', 16:54:43 'A'): the followed app reports
  # turn-by-turn guidance now (navcamd: its guide values are fresh), set for an app other than kovaNaviV2, whose messages always carried
  # it and stay byte for byte without this field (kovapilot/navigation/guidance.py guidance_reported). False: no guidance values. The
  # Bool takes a free bit of the data section, so a message without it keeps its logged bytes.
  # KOVA: v2 말고 다른 앱이 턴 안내 값을 보내는 중(v2 는 이 칸 없이 그대로) — 데이터 칸 빈 비트라 이 칸 없는 글은 바이트 그대로.
  guidanceReported @25 :Bool;

  # KOVA kova_sectionavgimpl_1213: km/h on the actual speed basis unless named raw; -1 unknown. KOVA: 실제 속도 기준, -1 모름.
  struct SectionAverage {
    active @0 :Bool;  # in a zone, or bridging a gap by wheel distance
    zoneId @1 :UInt32;  # the zones of this navcamd run, from 1
    limitKph @2 :UInt16;
    targetAverageKph @3 :UInt16;  # the limit - 2
    averageKph @4 :Float32 = -1.0;  # now: 0x4B4 / 1.03, else the comma's count from a seen start
    averageSource @5 :AverageSource;
    carAverageRaw @6 :UInt16;  # 0x4B4 POS_RANGE_AVG_SPEED as sent inside a zone (cluster basis), 0 none
    # the app's v2 section average_kph, overall_average_kph, remaining_time_sec, progress and sdi block_average_kph, block_time_sec
    # as sent, recorded only (their meaning is unknown)
    appAverageKph @7 :Float32 = -1.0;
    appOverallAverageKph @8 :Float32 = -1.0;
    appRemainingTimeS @9 :Float32 = -1.0;
    appProgress @10 :Float32 = -1.0;
    appBlockAverageKph @11 :Float32 = -1.0;
    appBlockTimeS @12 :Float32 = -1.0;
    remainingM @13 :Float32 = -1.0;  # the app's remaining distance, counted down with wheel distance since its report
    elapsedS @14 :Float32 = -1.0;  # since a seen start
    traveledM @15 :Float32 = -1.0;  # since a seen start: vEgo distance x 1.011 (GPS / vEgo on an IONIQ 9)
    traveledRawM @16 :Float32 = -1.0;  # the same, vEgo distance
    targetKph @17 :UInt16;  # within [limit x 0.8, min(set speed, limit + 20)]; 0 none
    state @18 :State;
    applied @19 :Bool;  # the car follows targetKph: never in stage 1
    startSeen @20 :Bool;
    gap @21 :Bool;  # no source reports the zone now

    enum AverageSource {
      none @0;
      car @1;  # 0x4B4 / 1.03
      comma @2;  # the comma's count from a seen start
    }

    enum State {
      none @0;  # outside a zone
      ok @1;
      cannotMeet @2;  # the lower bound still ends above the target average
      startUnknown @3;  # the start was not seen: the average only, no raising
      unknown @4;  # no average, or the limit changed inside
    }
  }

  struct Guide {
    valid @0 :Bool;
    turnType @1 :Int32;  # TMAP turn code (carrot nTBTTurnType), -1 none
    distanceM @2 :Float32;
    timeS @3 :Float32;
    mainText @4 :Text;
    roadName @5 :Text;
    nearDirection @6 :Text;
    farDirection @7 :Text;
  }

  enum Source {
    none @0;
    kovaNaviV2 @1;  # carrot modified TMAP, WebSocket v2 on TCP 7714
    kovaNaviLegacy @2;  # UDP 7706 JSON: cameras, and its road limit and guide fields when sent (KOVA kova_navfill_1215)
    kovaNmirror @3;  # KOVA kova_nmirrorimpl_1215: nMirror2, UDP 3843 JSON: road limit, cameras, sections, bumps; no guidance
  }
}

# KOVA lane line camera (openpilot/kovapilot/vision/laned.py, process kovalaned, steering.lane_camera_nav_edge 1 or 2;
# kova_laneguardfix_1203): the carrot xiaoge lane model (lane.onnx, kovapilot/vision/lane_inference.py) on the road camera
# Y plane, one message per result, a result every 0.4 s (about 2.5 Hz). Logged for tuning after drives; the automatic lane
# change (modeld) reads leftDashedCount / rightDashedCount for rule R (kovapilot/vision/lane_camera.py).
# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): the reserved struct of Event kovaLaneLine @113 (was @156): CustomReserved6 renamed, its ID kept.
struct KovaLaneLine @0xf98d843bfd7004a3 {
  frameId @0 :UInt32;  # road camera frame of this result (VisionIpc frame_id); 0 without a frame
  timestampSof @1 :UInt64;  # that frame's start of frame, ns (camerad clock); 0 without a frame
  valid @2 :Bool;  # OpenCV and the model loaded and this frame ran (lane_inference valid)
  leftType @3 :Int8;  # lane_inference leftLine: -1 no candidate, 0 dashed (class 1), 1 solid (classes 0, 2, 5)
  rightType @4 :Int8;  # lane_inference rightLine, the same
  leftConf @5 :Float32;  # lane_inference leftConf: class score of the chosen candidate, 0 without one
  rightConf @6 :Float32;  # lane_inference rightConf
  # dashed results in a row on that side, neighbouring results at most 0.8 s apart by timestampSof (rule R: >= 3); 0 after
  # a solid line, no candidate or an invalid result; at most 255
  leftDashedCount @7 :UInt8;
  rightDashedCount @8 :UInt8;
  candidates @9 :UInt8;  # lane_inference candidatesCount: lines kept after the mask checks, at most 255
  inferenceMs @10 :Float32;  # wall time of infer() for this frame, ms (carrot last_lane_inference_ms)
  threadCpuMs @11 :Float32;  # CPU time of the kovalaned thread for it, ms (time.thread_time; OpenCV worker threads not included)
}

# KOVA road speed limit sync as card runs it (navigation.road_speed_limit_sync, kovapilot/longitudinal/road_limit_sync.py;
# kova_speedfix_1204, janpoo 2026-12-04 09:04): card sends it every step on cars where KOVA owns the set speed, and plannerd
# lets the road speed limit profile slow the car only while mode is 2 and follows (kovapilot/bridges/road_limit_sync.py).
# KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): the reserved struct of Event kovaRoadLimitSync @114 (was @157): CustomReserved7 renamed, its ID kept.
struct KovaRoadLimitSync @0xb86e6369214c01c8 {
  mode @0 :UInt8;  # the setting card runs now: 0 off, 1 raise only, 2 raise and lower
  limitNumber @1 :UInt8;  # the last valid limit as the cluster shows it (km/h, mph on an imperial car), 0 none
  # mode 2: the cluster number is set to that limit, or will be once it has lasted 3 s; false after the driver changed the
  # set speed under that limit (until a different limit held 3 s or a new engagement), and with mode 0 or 1
  follows @2 :Bool;
}
