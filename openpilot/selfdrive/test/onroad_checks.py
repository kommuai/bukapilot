import json
from collections import Counter

import numpy as np


def check_cloudlog_size(messages, limit: float) -> None:
  assert sum(len(msg.as_builder().to_bytes()) for msg in messages) < limit
  counts = Counter(json.loads(msg.logMessage)['filename'] for msg in messages)
  big_logs = [filename for filename, count in counts.most_common(3) if count / sum(counts.values()) > 30.]
  assert len(big_logs) == 0, f"Log spam: {big_logs}"


def check_memory_usage(samples: list[int]) -> None:
  # Memory use grows as the MSGQ buffers fill. Check for larger increases.
  assert np.average(samples) <= 80, "Average memory usage too high"
  assert np.max(np.diff(samples)) <= 4, "Max memory increase too high"
  assert np.average(np.diff(samples)) <= 1, "Average memory increase too high"
