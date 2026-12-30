import re
from collections.abc import Collection

from opendbc.car.carlog import carlog
from opendbc.car.values import PLATFORMS

_CAR_DOC_NAME_RE = re.compile(r"\s+\d{4}(-\d{2})?.*$")


def _car_doc_stem(name: str) -> str:
  return _CAR_DOC_NAME_RE.sub("", name).casefold().strip()


def resolve_forced_car(forced_car: str | None, interface_names: Collection[str]) -> str | None:
  if forced_car is None:
    return None
  forced_car = forced_car.strip()
  if not forced_car:
    return None
  if forced_car in interface_names:
    return forced_car

  forced_cf = forced_car.casefold()
  forced_stem = _car_doc_stem(forced_car)
  matches: set[str] = set()

  for platform_str, platform in PLATFORMS.items():
    if platform_str not in interface_names:
      continue
    if platform_str.casefold() == forced_cf:
      return platform_str
    for doc in platform.config.car_docs:
      if doc.name == forced_car or doc.name.casefold() == forced_cf:
        return platform_str
      if _car_doc_stem(doc.name) == forced_stem:
        matches.add(platform_str)

  if len(matches) == 1:
    return matches.pop()
  if len(matches) > 1:
    carlog.error({"event": "ambiguous CarName", "CarName": forced_car, "candidates": sorted(matches)})
  else:
    carlog.error({"event": "invalid CarName", "CarName": forced_car})
  return None
