# 얼린 옛 cereal (kova_up10_1215 5부 B)

`../migrate_kova_fields.py` 가 옛 rlog 를 그때 schema 로 읽으려고 얼려 둔 사본(읽기만 — 고치지 않음).

| 폴더 | 무엇 | 출처 |
|---|---|---|
| `master_jh_2284bc3f7/` | master-jh 2284bc3f7 로 찍은 기록 (우리 칸이 순정 struct 안, DriverMonitoringState disableReason @16, 우리 이벤트 Event @154~157, 우리 onroad 이벤트 @106~) | `openpilot/cereal/{log,custom,deprecated}.capnp`·`include/c++.capnp` @2284bc3f7, `car.capnp` = opendbc 61c07777e `opendbc/car/car.capnp` |
| `v10_c50da336e/` | master-jh-v1.0 c50da336e(B 전, 1.0 위) 로 찍은 기록 (disableReason @18, 나머지 우리 칸 자리는 같음) | 같은 파일 @c50da336e, `car.capnp` = opendbc aeb83b200 |

- 바꾼 것은 파일·struct ID(`@0x…`)뿐: master-jh 는 원래 ID XOR `Kova_old`(0x4b6f76615f6f6c64), v10 은 XOR `Kova_v10`(0x4b6f76615f763130). capnp 는 같은 ID 둘을 한 프로세스에서 거부해서(Duplicate ID), 새 cereal 과 둘을 같이 읽으려고 바꿈. ID 는 메시지 바이트에 없어 옛 rlog 읽기는 그대로(ID 를 되돌리면 출처 파일과 바이트까지 같음 — 5부 p5/s/freeze_ids2.py 로 잰 것).
- 흡수 때: 새로 얼릴 판이 생기면 같은 꼴로 폴더 하나 더(ID 는 다른 XOR 값으로).
