import os
from typing import cast

from openpilot.common.hardware.base import HardwareBase
from openpilot.common.hardware.comma.hardware import HardwareComma
from openpilot.common.hardware.pc.hardware import HardwarePc

AGNOS = os.path.isfile('/AGNOS')
KA2 = os.path.exists('/KA2')
COMMA_HARDWARE = AGNOS and not KA2
PC = not AGNOS and not KA2


if KA2:
  from openpilot.common.hardware.ka2.hardware import HardwareKa2
  HARDWARE = cast(HardwareBase, HardwareKa2())
elif COMMA_HARDWARE:
  HARDWARE = cast(HardwareBase, HardwareComma())
else:
  HARDWARE = cast(HardwareBase, HardwarePc())
