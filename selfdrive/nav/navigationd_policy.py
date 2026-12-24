from math import isfinite
import json
import re

from openpilot.selfdrive.nav.destination_store import read_stop_list


def safe_nav_log_value(value, max_length=160) -> str:
  return ''.join(
    char if char.isprintable() else f'\\u{ord(char):04x}'
    for char in str(value)[:max_length]
  )



MAX_NAV_ROUTE_FAILURE_DETAIL = 240


def safe_nav_failure_value(value, max_length=MAX_NAV_ROUTE_FAILURE_DETAIL) -> str:
  text = safe_nav_log_value(value, max_length * 2)
  text = re.sub(r'(?i)([?&]access_token=)[^&\s]+', r'\1[redacted]', text)
  text = re.sub(r'\b(?:pk|sk)\.[A-Za-z0-9._-]+\b', '[redacted]', text)
  return text[:max_length]


def make_nav_route_failure(request_id, code, source, stage, detail, message='') -> dict:
  safe_detail = safe_nav_failure_value(detail) or 'Failure handler received an empty detail field'
  safe_code = safe_nav_failure_value(code, 48).lower()
  safe_code = re.sub(r'[^a-z0-9_.-]', '_', safe_code) or 'route_failure_code_missing'
  safe_source = safe_nav_failure_value(source or 'device', 24).lower() or 'device'
  safe_stage = safe_nav_failure_value(stage or 'route_processing', 40).lower() or 'route_processing'
  safe_message = safe_nav_failure_value(message or safe_detail, 120) or safe_detail[:120]
  result = {
    'code': safe_code,
    'source': safe_source,
    'stage': safe_stage,
    'message': safe_message,
    'detail': safe_detail,
  }
  safe_request_id = safe_nav_failure_value(request_id, 100)
  if safe_request_id:
    result['requestId'] = safe_request_id
  return result


def parse_nav_route_failure(raw) -> dict | None:
  if raw in (None, '', b''):
    return None
  if isinstance(raw, bytes):
    raw = raw.decode('utf-8', errors='replace')
  try:
    value = json.loads(raw) if isinstance(raw, str) else raw
  except (TypeError, ValueError, json.JSONDecodeError) as error:
    return make_nav_route_failure(
      '', 'failure_payload_invalid', 'device', 'params_decode',
      f'NavRouteRequestFailure is not valid JSON ({type(error).__name__})',
    )
  if not isinstance(value, dict):
    return make_nav_route_failure(
      '', 'failure_payload_invalid', 'device', 'params_decode',
      'NavRouteRequestFailure did not contain a JSON object',
    )
  detail = value.get('detail') or value.get('reason') or value.get('error')
  code = value.get('code') or value.get('failureCode') or value.get('reason') or 'failure_code_missing'
  if not detail:
    detail = 'NavRouteRequestFailure did not include detail, reason or error'
    code = 'failure_detail_missing'
  return make_nav_route_failure(
    value.get('requestId'), code, value.get('source') or value.get('failureSource') or 'device',
    value.get('stage') or value.get('failureStage') or 'route_processing', detail,
    value.get('message') or '',
  )


SAME_ROUTE_REROUTE_HOLD_SECONDS = 30.0
SAME_ROUTE_REROUTE_DISTANCE_M = 40.0
ROUTE_FAILURE_RETRY_LIMIT = 3
NAV_STATIONARY_SPEED_MPS = 0.5


def nav_location_sources_match(request_source, current_source) -> bool:
  return request_source in ('device', 'phone', 'combined') and request_source == current_source


def route_failure_retry_ready(now, cooldown_until, failures) -> bool:
  return failures >= ROUTE_FAILURE_RETRY_LIMIT and now >= cooldown_until


def has_persistent_nav_stops(params) -> bool:
  return bool(read_stop_list(params))


def same_route_reroute_blocked(now, hold_until, current_position, accepted_position) -> bool:
  if now >= hold_until or current_position is None or accepted_position is None:
    return False
  try:
    moved_m = float(current_position.distance_to(accepted_position))
  except (TypeError, ValueError):
    return False
  return isfinite(moved_m) and moved_m < SAME_ROUTE_REROUTE_DISTANCE_M


def should_hold_stopped_position(source, last_source, has_position, has_timestamp, car_state_live, speed) -> bool:
  active_sources = ('device', 'phone', 'combined')
  source_continuous = source == last_source and source in active_sources
  source_temporarily_missing_while_stopped = source == 'none' and last_source in active_sources
  return ((source_continuous or source_temporarily_missing_while_stopped)
          and has_position and has_timestamp and car_state_live
          and isfinite(speed) and 0 <= speed < NAV_STATIONARY_SPEED_MPS)


def should_wait_for_gps(location_valid, request_pending) -> bool:
  return not location_valid and not request_pending


def should_keep_installed_route(has_route, has_route_data, has_navigation) -> bool:
  """Keep valid route geometry while a GPS-source handoff requests a replacement."""
  return bool(has_route and has_route_data and has_navigation)
