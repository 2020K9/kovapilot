"""KOVA kova_up10_1215: comma openpilot 1.0 behaviour kept off — janpoo 12/16 07:04:16 '졸음감지만 따르지 말고 진행하자',
07:14:19 '2번' (all of 1.0 is followed but the sleep detection). One line turns one on; nothing else reads a setting, and the comma 1.0
code under each stays as comma wrote it. KOVA: 순정 1.0 가운데 졸음 감지만 꺼 둠(나머지는 다 따름). 켜려면 그 줄만 True.
"""

# comma always-on sleep detection (#39517 'Sleep Detected' also while not engaged) and the lockout after 15 sleep alerts
# (#39584 'Unavailable Until Restart'). Off: driver monitoring as in master-jh. KOVA: 늘 켜진 졸음 감지·15번 잠금(끔 = 지금처럼).
DM_ALWAYS_ON_SLEEP = False
DM_SLEEP_LOCKOUT = False
