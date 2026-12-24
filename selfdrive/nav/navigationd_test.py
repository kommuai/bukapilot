import unittest

from openpilot.selfdrive.nav.navigationd_policy import (
  has_persistent_nav_stops, route_failure_retry_ready,
  same_route_reroute_blocked, nav_location_sources_match, should_wait_for_gps,
  should_hold_stopped_position, safe_nav_log_value, make_nav_route_failure,
  parse_nav_route_failure, should_keep_installed_route,
)


class Params:
  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    value = self.values.get(key)
    return value is True or value in (b'1', b'true', '1', 'true')


def stop(stop_id='stop-a'):
  return {
    'id': stop_id, 'name': 'A', 'place_name': 'A',
    'latitude': 3.1, 'longitude': 101.5,
  }


class NavigationRecoveryTest(unittest.TestCase):
  def test_route_source_must_match_and_be_supported(self):
    self.assertTrue(nav_location_sources_match('device', 'device'))
    self.assertTrue(nav_location_sources_match('phone', 'phone'))
    self.assertTrue(nav_location_sources_match('combined', 'combined'))
    self.assertFalse(nav_location_sources_match('device', 'phone'))
    self.assertFalse(nav_location_sources_match(None, None))
    self.assertFalse(nav_location_sources_match('invalid', 'invalid'))

  def test_navigationd_starts_for_persisted_stops(self):
    params = Params({'NavStopList': [stop()]})

    self.assertTrue(has_persistent_nav_stops(params))
    self.assertFalse(has_persistent_nav_stops(Params({'NavStopList': '[]'})))

  def test_stopped_position_hold_requires_live_stopped_vehicle_and_known_last_source(self):
    self.assertTrue(should_hold_stopped_position('phone', 'phone', True, True, True, 0.0))
    self.assertTrue(should_hold_stopped_position('device', 'device', True, True, True, 0.2))
    self.assertTrue(should_hold_stopped_position('none', 'phone', True, True, True, 0.0))
    self.assertTrue(should_hold_stopped_position('none', 'device', True, True, True, 0.2))
    self.assertFalse(should_hold_stopped_position('none', 'none', True, True, True, 0.0))
    self.assertFalse(should_hold_stopped_position('device', 'phone', True, True, True, 0.0))
    self.assertFalse(should_hold_stopped_position('phone', 'phone', True, True, True, 0.5))
    self.assertFalse(should_hold_stopped_position('none', 'phone', True, True, True, 0.5))
    self.assertFalse(should_hold_stopped_position('phone', 'phone', True, True, False, 0.0))
    self.assertFalse(should_hold_stopped_position('none', 'phone', True, True, False, 0.0))
    self.assertFalse(should_hold_stopped_position('none', 'phone', False, True, True, 0.0))


  def test_navigation_log_values_escape_line_breaks_and_are_bounded(self):
    self.assertEqual(
      safe_nav_log_value('fallback\r\nforged=value'),
      r'fallback\u000d\u000aforged=value',
    )
    self.assertEqual(len(safe_nav_log_value('x' * 200)), 160)

  def test_route_failure_payload_preserves_details_and_sanitises_boundaries(self):
    failure = make_nav_route_failure(
      'request-1', 'route_request_timeout', 'device', 'app_response_wait',
      'Mapbox request failed\r\naccess_token=sk.secret pk.public',
    )
    self.assertEqual(failure['code'], 'route_request_timeout')
    self.assertEqual(failure['source'], 'device')
    self.assertEqual(failure['stage'], 'app_response_wait')
    self.assertNotIn('sk.secret', failure['detail'])
    self.assertNotIn('pk.public', failure['detail'])
    self.assertNotIn('\r', failure['detail'])
    self.assertLessEqual(len(failure['detail']), 240)
    self.assertEqual(parse_nav_route_failure('not-json')['code'], 'failure_payload_invalid')
    self.assertEqual(parse_nav_route_failure('[]')['code'], 'failure_payload_invalid')
    missing_detail = parse_nav_route_failure('{"requestId":"request-2"}')
    self.assertEqual(missing_detail['code'], 'failure_detail_missing')
    self.assertIn('did not include detail', missing_detail['detail'])
    legacy = parse_nav_route_failure('{"requestId":"request-3","reason":"timeout"}')
    self.assertEqual(legacy['code'], 'timeout')
    self.assertEqual(legacy['detail'], 'timeout')

  def test_pending_route_request_does_not_show_waiting_for_gps_during_fix_gap(self):
    self.assertFalse(should_wait_for_gps(False, True))
    self.assertTrue(should_wait_for_gps(False, False))
    self.assertFalse(should_wait_for_gps(True, False))

  def test_location_source_handoff_keeps_only_a_valid_installed_route(self):
    self.assertTrue(should_keep_installed_route(True, True, True))
    self.assertFalse(should_keep_installed_route(False, True, True))
    self.assertFalse(should_keep_installed_route(True, False, True))
    self.assertFalse(should_keep_installed_route(True, True, False))

  def test_route_failure_retries_after_cooldown(self):
    self.assertFalse(route_failure_retry_ready(129.0, 130.0, 3))
    self.assertTrue(route_failure_retry_ready(130.0, 130.0, 3))
    self.assertFalse(route_failure_retry_ready(130.0, 130.0, 2))

  def test_same_route_guard_allows_reroute_after_movement(self):
    accepted = type('Position', (), {'distance_to': lambda self, other: 0.0})()
    current = type('Position', (), {'distance_to': lambda self, other: 0.0})()

    self.assertTrue(same_route_reroute_blocked(100.0, 200.0, current, accepted))

    moved = type('Position', (), {'distance_to': lambda self, other: 50.0})()
    self.assertFalse(same_route_reroute_blocked(100.0, 200.0, moved, accepted))


if __name__ == '__main__':
  unittest.main()
