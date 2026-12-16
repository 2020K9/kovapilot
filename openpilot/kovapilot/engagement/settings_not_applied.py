"""KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A, 글 1582710210638778463: a mixed boot whose putting back failed too refuses to turn
driving assistance on and shows 'settings not applied - reboot'; 12/17 00:48:25 글 1582786486133195004 '추천대로해' = D13 B): a boot whose
reserved settings were not applied refuses driving assistance.

manager_init puts the values kovaweb reserved for the next boot in place once, before any reader starts
(config/kova_params.py KovaParamsStore.initialize_storage). Its journal stays when that did not end as one bundle: mixed (a stock key holds
the new value beside the old KovaParams and putting it back failed too), journalUnreadable (the journal cannot be read and the boot could
not finish it forward), unverified (a store or a stock key cannot be read back) or unfinished (the old values read back, but the journal
could not be removed - the values agree, the apply did not end); apply_problem() then is not None. selfdrived works this out once as it
starts (after manager_init): a journal and a problem - or a journal that cannot be looked at, or an error on the way - refuse the whole
boot (fail-closed): kovaSettingsNotApplied every step, an entry block. Only initialize_storage writes and removes the journal, and
kovaweb's saves carry the finished journal id on, so the answer holds for the boot. No journal (replay, tests, a PC, every boot whose
apply finished or had nothing reserved): nothing changes. A finished journal that could not be removed (KovaParams names it) is no
problem (apply_problem() None, the values are the new ones): the next boot removes it.
KOVA: 예약 설정 반영이 한 묶음으로 안 끝난 부팅(일지 남음 + apply_problem 있음 · 일지를 못 봄 · 계산 오류 = 거절) = 그 부팅 내내 주행 보조
켜기 거절. 일지 없으면(재생·시험·PC·끝난 부팅) 그대로.
"""
import os

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend


def boot_settings_not_applied(params=None) -> bool:
  """True: refuse driving assistance this boot. params: the Params selfdrived reads (None: a new Params())."""
  try:
    backend = ParamsKovaParamsBackend(params)
    try:
      os.lstat(backend.journal_path())
    except (FileNotFoundError, NotADirectoryError):
      return False  # no journal: nothing reserved was left unapplied
    problem = KovaParamsStore(backend).apply_problem()
  except Exception:
    cloudlog.exception("kova_settings_not_applied: the boot apply cannot be checked, driving assistance refused this boot")
    return True
  if problem is None:
    return False
  cloudlog.event("kova_settings_not_applied", error=True, state=problem.get("state"), keys=problem.get("keys"))
  return True
