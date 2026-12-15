"""KOVA addon: what kovapilot adds to the stock openpilot files, kept here so a stock file only imports and calls it.

Each module is named after the stock file it serves (events.py -> selfdrive/selfdrived/events.py, plannerd.py ->
selfdrive/controls/plannerd.py, ...). The stock file keeps an import and one to a few calling lines, each marked # KOVA;
the next comma absorb then only moves those lines (docs/KOVA_UPSTREAM_LEDGER.md).
KOVA: 순정 파일엔 가져오기 + 부르는 줄만, 몸통은 여기(janpoo 12/16 07:04 'addon 처럼').
"""
