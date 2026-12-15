# 콤마의 Tailscale VPN

## 최초 설치

1. Tailscale은 Gateway가 알아서 설치한다. 콤마에 Tailscale이 없으면 Gateway가 켜진 뒤 인터넷이 되는 대로 고정된 공식 Linux ARM64 정적 패키지(`openpilot/kovapilot/gateway/tailscale_install.py`의 `VERSION`, `pkgs.tailscale.com/stable`)를 받는다. 코드에 고정한 SHA-256과 같을 때만 `tailscale`·`tailscaled` 두 파일을 `/data/kova/tailscale`에 풀어 넣고 바로 `tailscaled`를 실행한다. (`/persist`는 Gateway가 쓸 수 없으므로 쓰지 않는다. 손으로 설치한 `/persist/kova/tailscale`이 있으면 그것을 계속 쓴다.) 받는 동안 상태는 `installing`, 실패하면 `installFailed`이며 30초부터 최대 15분 간격으로 다시 시도한다. 받은 압축 파일은 `/data/kova/gateway`에 잠시 두었다가 지우고, 두 실행 파일(약 70MB)과 노드 상태만 남는다. 버전을 올릴 때는 `VERSION`과 공식 `.sha256` 값을 함께 바꾼다.
2. 인터넷 없이 설치해야 하면 예전처럼 정차한 콤마에 아카이브를 복사한 뒤 kovapilot 루트에서 Gateway와 같은 사용자로 `/persist/kova/tailscale`에 설치한다(`/persist`를 `sudo mount -o remount,rw /persist`로 잠깐 쓰기 가능하게 하고, `/persist/kova` 주인을 Gateway 사용자로 둔다).

   ```bash
   bash scripts/install_kova_tailscale.sh /path/to/tailscale_VERSION_arm64.tgz EXPECTED_SHA256
   ```

3. [KovaLink Gateway 소유자 인증](KOVALINK_GATEWAY.md)을 구성하고 같은 Wi-Fi 또는 핫스팟에서 KovaLink와 콤마를 등록한다.
4. tailnet에서 [MagicDNS와 HTTPS](https://tailscale.com/docs/how-to/set-up-https-certificates)를 설정하고 [접근 정책](https://tailscale.com/docs/features/access-control/grants)으로 소유자 기기에서 이 노드의 TCP 443에 접근하도록 허용한다. 공개 인증서 발급 시 노드 이름은 Certificate Transparency 로그에 남는다.
5. 콤마 시동을 끄거나 P단에 둔 상태에서 KovaLink의 **장치 연결 → Tailscale VPN → Tailscale 연결**을 선택한다. **브라우저에서 로그인**이 표시되면 누른 뒤 공식 Tailscale 페이지에서 장치 등록을 완료한다. tailnet에 장치 승인 정책이 있으면 관리자 화면의 승인도 필요하다.
6. 휴대폰의 Tailscale 앱을 같은 tailnet에 연결하고 KovaLink에서 **VPN으로 상태 보기**를 선택한다.

## 동작 범위

- Gateway가 소유자 인증 구성과 설치된 바이너리를 확인하면 `tailscaled`를 userspace 모드로 실행한다. 실행 파일과 노드 상태는 `/persist/kova/tailscale`에 있고, 기존 Wi-Fi 서비스는 자체 바인딩을 사용한다. 콤마는 exit node나 서브넷 경로를 광고하지 않으며 Tailscale DNS와 서브넷 경로를 적용하지 않는다.
- 등록과 해제는 기존 Wi-Fi TLS/소유자 인증을 거치고, 시동이 꺼져 있거나 P단에 정차해 openpilot이 꺼져 있을 때만 된다. KovaLink는 Tailscale 로그인 URL을 시스템 브라우저로 넘긴다.
- Tailscale Serve는 별도 loopback 포트의 `GET /v1/vpn/device`만 제공한다. 클라이언트는 페어링된 콤마에서 확인한 노드 DNS 이름과 일반 TLS 인증서 검증을 사용한다. VPN 요청에는 소유자 토큰에서 파생된 읽기 전용 토큰을 사용한다. 장치 버전, 브랜치, 커밋과 현재 주행 정보 스냅샷을 응답한다.
- 연결 해제는 Wi-Fi의 소유자 연결에서 수행할 수 있다. 장치에 접근할 수 없으면 Tailscale 관리자 콘솔의 Machines에서 해당 노드의 권한을 회수할 수 있다.

정차 벤치에서 모바일 데이터 접속, 정상 재부팅, AGNOS 슬롯 전환, 권한 회수 후 접속 거절, 기존 Wi-Fi 접속 유지 여부를 각각 확인한다.

## VPN IP로 전체 기능 (2026-11-27)

- DNS·`tailscale serve`·HTTPS 인증서를 쓰지 않는다. VPN이 켜지면 `GET /v1/vpn`이 `{"state": "connected", "host": "100.x.y.z", "port": 8083}`을 준다.
- 콤마의 Tailscale은 userspace라 tailnet에서 `100.x:<port>`로 온 연결을 콤마의 `127.0.0.1:<port>`로 넘긴다. Gateway는 `127.0.0.1:8083`에 Wi-Fi와 같은 인증서로 TLS를 연다. 여기로 온 요청은 전부 소유자 토큰이 있어야 하고(없으면 401 Bearer), `Origin`이 있으면 403, 소유자 등록(`/v1/owner/*`)은 쓰지 않는다. `/v1/health`는 `bindScope: tailnet`, `authentication: bearer`.
- 평문 내부 API(`127.0.0.1:8082`)는 연결의 상대편 소켓이 실행 중인 tailscaled 것이면(`/proc/net/tcp*`의 inode와 `/proc/<pid>/fd`로 확인, 모르면 거절) 403으로 막는다. tailnet 기기가 토큰 없이 내부 API에 닿지 못하게 하려는 것이다.
- 켜기·끄기: 부팅하면 로그인돼 있는 한 알아서 켠다(`Stopped`이면 `up`). 소유자가 앱에서 끄거나(`POST /v1/vpn/stop` → `tailscale down`) 콤마 화면에서 사용자가 지금 쓰는 Wi-Fi를 잊거나 다른 Wi-Fi로 바꾸거나 테더링을 켜면(`system/ui/lib/wifi_manager.py` → `/dev/shm/kova_vpn_network_cut`) 끄고 `/dev/shm/kova_vpn_off`를 남긴다. 그 동안은 네트워크가 돌아와도 꺼진 채(`stopped`)이고, 앱의 'VPN 켜기'(`connect`)나 재부팅(`/dev/shm` 비워짐) 때 다시 켠다. 핫스팟·공유기가 꺼지는 것은 신호 끊김과 구분되지 않아 끄지 않는다.
- 카메라(WebRTC)는 userspace Tailscale에서 콤마가 tailnet으로 UDP를 보내지 못해 VPN으로는 안 될 수 있다(미확인).
- 링크 실험실 접속 키(`GET /v1/lab-access`·`POST /v1/lab-access/install`, kova_labkey_1204)는 VPN에서도 같은 소유자 토큰으로 쓴다. 응답의 `tailscale`(`state`·`dnsName`·`ipv4`)은 위 상태와 마지막 `tailscale status --json`에서 읽는다(새 명령 없음). 자세한 것은 [KovaLink Gateway](KOVALINK_GATEWAY.md)의 'Lab access key' 절.
