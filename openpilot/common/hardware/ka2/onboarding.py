from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.version import terms_version, training_version
from openpilot.system.athena.registration import UNREGISTERED_DONGLE_ID


def _ka2_was_configured(params: Params) -> bool:
  if params.get("CarParams") is not None or params.get("CarName") is not None:
    return True
  return params.get("LiveParameters") is not None


def ensure_ka2_onboarding_params(params: Params) -> None:
  """Align openpilot 1.0 startup gates with Kommu KA2 onboarding (mobile app, not device UI)."""
  if params.get("HasAcceptedTerms") == terms_version and params.get("CompletedTrainingVersion") == training_version:
    return

  dongle = params.get("DongleId")
  if not dongle or dongle == UNREGISTERED_DONGLE_ID or not _ka2_was_configured(params):
    return

  params.put("HasAcceptedTerms", terms_version, block=True)
  params.put("CompletedTrainingVersion", training_version, block=True)
  cloudlog.event("KA2 migrated onboarding params for openpilot 1.0")