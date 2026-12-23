"""
A TensorRT .engine with one input and one output, run on the boat's GPU. ROS-free.

Without PyTorch (its CUDA build for the Thor is not needed for this): the buffers come from the
GPU driver itself, libcuda through ctypes, TensorRT's Python package runs the engine. Make the
.engine on the computer it runs on: trtexec, docs/daily-startup.md section 16.

    model = TrtModel('/models/x.engine')
    model.input_shape                     # (1, 3, 736, 1280)
    output = model(blob)                  # numpy in, numpy out; the next call writes over it
"""

import ctypes

import numpy as np

VOID = ctypes.c_void_p


class Cuda:
    """The few driver calls a model needs, on the GPU's primary context (TensorRT's own)."""

    def __init__(self):
        self.lib = ctypes.CDLL('libcuda.so.1')
        self.call('cuInit', ctypes.c_uint(0))
        device, self.context = ctypes.c_int(), VOID()
        self.call('cuDeviceGet', ctypes.byref(device), ctypes.c_int(0))
        self.call('cuDevicePrimaryCtxRetain', ctypes.byref(self.context), device)
        self.use()
        self.stream = VOID()
        self.call('cuStreamCreate', ctypes.byref(self.stream), ctypes.c_uint(0))

    def call(self, name, *args):
        code = getattr(self.lib, name)(*args)
        if code:
            text = ctypes.c_char_p()
            self.lib.cuGetErrorName(code, ctypes.byref(text))
            raise RuntimeError(f'{name}: {(text.value or b"?").decode()} ({code})')

    def use(self):
        """Make our context this thread's: the ZED SDK has one of its own."""
        self.call('cuCtxSetCurrent', self.context)

    def device_buffer(self, size):
        out = ctypes.c_uint64()
        self.call('cuMemAlloc_v2', ctypes.byref(out), ctypes.c_size_t(size))
        return out

    def host_array(self, shape, dtype):
        """Return a numpy array in memory the GPU copies from and to at full speed."""
        size = int(np.prod(shape)) * np.dtype(dtype).itemsize
        out = VOID()
        self.call('cuMemAllocHost_v2', ctypes.byref(out), ctypes.c_size_t(size))
        raw = (ctypes.c_ubyte * size).from_address(out.value)
        return np.frombuffer(raw, dtype=dtype).reshape(shape)

    def to_device(self, buffer, array):
        self.call('cuMemcpyHtoDAsync_v2', buffer, VOID(array.ctypes.data),
                  ctypes.c_size_t(array.nbytes), self.stream)

    def to_host(self, array, buffer):
        self.call('cuMemcpyDtoHAsync_v2', VOID(array.ctypes.data), buffer,
                  ctypes.c_size_t(array.nbytes), self.stream)

    def wait(self):
        self.call('cuStreamSynchronize', self.stream)


class TrtModel:

    def __init__(self, path):
        import tensorrt as trt
        self.cuda = Cuda()
        with open(path, 'rb') as f:
            self.engine = trt.Runtime(trt.Logger(trt.Logger.WARNING)) \
                .deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f'{path}: not an engine of this TensorRT ({trt.__version__}) '
                               'and GPU; make it again with trtexec')
        self.context = self.engine.create_execution_context()
        ends = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            kind = 'in' if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT \
                else 'out'
            if kind in ends:
                raise RuntimeError(f'{path}: more than one {kind}put')
            shape = tuple(self.engine.get_tensor_shape(name))
            host = self.cuda.host_array(
                shape, trt.nptype(self.engine.get_tensor_dtype(name)))
            device = self.cuda.device_buffer(host.nbytes)
            self.context.set_tensor_address(name, device.value)
            ends[kind] = (host, device)
        self.input, self.input_device = ends['in']
        self.output, self.output_device = ends['out']
        self.input_shape, self.output_shape = self.input.shape, self.output.shape

    def __call__(self, blob):
        self.cuda.use()
        np.copyto(self.input, blob, casting='same_kind')
        self.cuda.to_device(self.input_device, self.input)
        if not self.context.execute_async_v3(self.cuda.stream.value):
            raise RuntimeError('TensorRT did not run the model')
        self.cuda.to_host(self.output, self.output_device)
        self.cuda.wait()
        return self.output
