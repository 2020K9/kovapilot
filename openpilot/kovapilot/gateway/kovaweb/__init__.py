"""kovaweb: the comma's settings web page (kova_kovaweb_1216, janpoo 12/16 09:01 · 09:06 · 09:16 plan 1~6).

KovaLink keeps its own app settings (road view and the like) and reads the device; owner registration, device settings,
the VPN, the lab access key, Git and restart are changed here, in a browser on the same Wi-Fi as the comma.
KOVA: 링크는 읽기만, 기기 바꾸기는 이 웹에서.
"""
from pathlib import Path

STATIC_DIR = Path(__file__).resolve().parent / "static"
