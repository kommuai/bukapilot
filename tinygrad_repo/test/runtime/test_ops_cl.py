import gc, unittest, weakref
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from tinygrad.device import BufferSpec, BufferStorage
from tinygrad.runtime.ops_cl import CLAllocator, CLDevice, enqueue_write_buffer

class TestOpenCLHelpers(unittest.TestCase):
  def test_async_write_holds_source_until_sync(self):
    device = SimpleNamespace(queue=None, pending_copyin=[], prof_ents={})
    buffer = SimpleNamespace(device="CL", base=SimpleNamespace(_buf=1234), offset=0, _base=None)
    source = np.arange(16, dtype=np.uint8)
    source_ref = weakref.ref(source)
    with patch("tinygrad.runtime.ops_cl.cl.clEnqueueWriteBuffer", new=lambda *args: 0), \
         patch("tinygrad.runtime.ops_cl.cl.clFinish", new=lambda *args: 0):
      enqueue_write_buffer(device, buffer, 0, memoryview(source))
      del source
      gc.collect()
      self.assertIsNotNone(source_ref())
      CLDevice._wait_signal(device, None, 0)
      gc.collect()
      self.assertIsNone(source_ref())

  def test_external_mem_is_borrowed(self):
    allocator = CLAllocator(SimpleNamespace(device="CL"))
    storage = BufferStorage(1234, 1234)
    with patch("tinygrad.runtime.ops_cl.cl.clReleaseMemObject", new=lambda *_: self.fail("released borrowed cl_mem")):
      allocator.free(storage, 16, BufferSpec(external_ptr=1234))

if __name__ == "__main__": unittest.main()
