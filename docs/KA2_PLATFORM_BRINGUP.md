# KA2 platform bring-up (openpilot 1.0 / `bumpbump`)

## Checklist

| Area | What | Where |
|------|------|--------|
| Log paths | `PC = not AGNOS and not KA2` → `/data/media/0/realdata/` | `openpilot/common/hardware/__init__.py` |
| hardwared | `npuUsagePercent` in cereal | `openpilot/cereal/log.capnp` |
| Panda safety | No SoC NRST on KA2 | `openpilot/common/hardware/ka2/hardware.py` |
| pandad | No auto-flash; wait for app firmware | `openpilot/selfdrive/pandad/pandad.py` |
| appbridged | 1.0 service names | `extrinsicsCalibration`, `vehicleParameters` |
| Registration | Kommu `runescapej` | `openpilot/system/athena/` |
| Uploader | Kommu backend + device log root | `openpilot/system/loggerd/uploader.py` |
| Controls | Car safety + ports | `opendbc_repo` (e.g. `2217fadf4` dual-layer safety) |
| Livestream encode | RGA + 1280×800 | `mpp_encoder.cc`, `loggerd.h` |
| Build | `.venv` + capnp headers | `tools/ka2_setup_build_venv.sh` |

## On device

```bash
cd /data/openpilot
# opendbc at 2217fadf4 for dual-layer safety (match bumpbump)
git -C opendbc_repo checkout 2217fadf4a4ef3aaba79d6fa89d20ed143409de4

export PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo:/data/openpilot/panda
/usr/local/venv/bin/python3 tools/ka2_bringup_verify.py

# Full: venv, encoderd rebuild, log dirs, manager (single instance)
# ./tools/ka2_platform_bringup.sh
```

Manager must run with `PYTHONPATH` pointing at repo root (not only `openpilot/`).

## Outstanding

- **Panda app firmware**: device may sit in bootstub until manual/SPI flash (`DEV-*`); pandad will not auto-flash on KA2.
- **panda submodule**: keep Kedua fork pointer (`8e4e6afb` chain), not comma `master`.
- **SPI device**: C++ `pandad` uses `/dev/spidev0.0`; confirm against hardware (`spidev1.0` on some KA2).