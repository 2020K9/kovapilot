"""What KovaLink shows of the last branch/commit change (gateway/link_switch.py).

KovaLink changes the comma's checkout in place (janpoo6427 2026-11-30); the
change itself is described by the state file of link_switch. ``KEY`` is the
param the earlier staged updates used; nothing reads or writes it anymore.
"""

KEY = "KovaGitUpdateRequest"
# queued: the folder is being changed. verifying: started after a change and
# being checked. Nothing else can be applied meanwhile.
ACTIVE_PHASES = ("queued", "verifying")
PHASES = ("queued", "staged", "verifying", "installed", "failed", "rolledBack")
PLAN_FIELDS = ("operation", "branch", "commit", "branchHead", "beforeHead", "beforeBranch")


def describe_request(request):
  if isinstance(request, dict) and request.get("phase") in PHASES and isinstance(request.get("branch"), str):
    described = {key: request[key] for key in ("phase", "branch", "commit", "reason", "beforeHead", "beforeBranch",
                                                "rolledBackFrom") if request.get(key) is not None}
    detail = request.get("detail")
    if isinstance(detail, list) and all(isinstance(name, str) for name in detail):
      described["detail"] = detail[:8]
    return described
  return None
