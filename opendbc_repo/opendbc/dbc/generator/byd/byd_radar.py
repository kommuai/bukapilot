from opendbc.dbc.generator.kommu._radar_common import radar_header


def generate():
  legacy = """VERSION ""


""" + radar_header("RADAR")
  seal6 = """VERSION ""

# BYD Seal 6 front radar (CAN-FD bus 1).
# Reverse-engineered from stock logs (2026-07-16--06-20-47).
# 16 object frames per cycle: 0x670..0x67f (64 bytes each), trigger on 0x67f.
# Header/status: 0x64e (8B), 0x66f (16B) — not required for track parsing.
#
# VLEAD_KPH @ bit 112: DO NOT USE for control. Route 2026-07-17--01-30-08 shows
# ~71% of "valid" tracks stuck at raw 11775 (~117.8 kph) and many at ~2560 (~25.6 kph)
# sentinels. Treating these as absolute speed caused phantom braking. openpilot derives
# vRel from LONG_DIST rate instead (see radar_interface.py).
#
# Range filtering (radar_interface.py):
# - Publish dRel up to 160m with stricter lateral/persistence above 100m.
# - Reject empty-slot sentinels: LONG_DIST >= 175m (~183–636m cluster).
# - Reject ~144m ghost band (LONG_DIST 138–153m) — correlates with near vision, not far leads.

""" + radar_header("RADAR") + """BO_ 1614 RADAR_STATUS_A: 8 RADAR
 SG_ SCAN_INDEX : 0|8@1+ (1,0) [0|255] "" XXX

BO_ 1647 RADAR_STATUS_B: 16 RADAR
 SG_ STATUS_INDEX : 0|8@1+ (1,0) [0|255] "" XXX

"""
  legacy_signals = """ SG_ COUNTER12_1 : 0|12@1+ (1,0) [0|65535] "" XXX
 SG_ TRACK_ID : 16|8@1+ (1,0) [0|255] "" XXX
 SG_ LEAD_VALID_COUNTER : 39|24@0+ (1,0) [0|16777215] "" XXX
 SG_ LONG_DIST_ALT : 71|16@0+ (0.01,0) [0|65535] "m" XXX
 SG_ LAT_DIST_ALT : 80|15@0- (0.01,0) [0|32767] "m" XXX
 SG_ VALID_COUNTER : 159|11@0+ (1,0) [0|2047] "" XXX
 SG_ UNKNOWN : 164|16@0- (1,0) [0|65535] "" XXX
 SG_ LONG_DIST : 194|16@0+ (0.01,0) [0|65535] "m" XXX
 SG_ LAT_DIST : 210|15@0- (0.01,0) [0|32767] "m" XXX
 SG_ COUNTER12_2 : 256|12@1+ (1,0) [0|65535] "" XXX
 SG_ CONFIDENCE : 273|25@0+ (2.98023233e-8,0) [0|33554431] "" XXX
 SG_ ALEAD : 365|13@0- (0.01,0) [0|8191] "ms-2" XXX
 SG_ VLEAD : 368|15@0- (0.01,0) [0|32767] "ms-1" XXX
 SG_ LAT_RELATED : 413|15@0- (0.01,0) [0|32767] "" XXX"""
  seal6_signals = """ SG_ SCAN_INDEX : 0|16@1+ (1,0) [0|65535] "" XXX
 SG_ TRACK_ID : 32|8@1+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 64|16@1+ (0.01,0) [0|655.35] "m" XXX
 SG_ VLEAD_KPH : 112|16@1+ (0.01,0) [0|655.35] "kph" XXX
 SG_ LAT_DIST : 240|16@1- (0.01,0) [-327.68|327.67] "m" XXX"""
  for i in range(10):
    legacy += f"BO_ {0x280 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{legacy_signals}\n\n"
  for i in range(16):
    seal6 += f"BO_ {0x670 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{seal6_signals}\n\n"
  return {"byd_radar_fd.dbc": legacy.rstrip() + "\n", "byd_radar_seal6_fd.dbc": seal6.rstrip() + "\n"}
