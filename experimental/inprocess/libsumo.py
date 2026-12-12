"""Opt-in psim2 backend for traci 1.28.0. See docs/INPROCESS.md.

Connection setup adapted from Eclipse SUMO tools/traci/connection.py
Copyright (C) 2008-2026 DLR and others. SPDX-License-Identifier: EPL-2.0
"""
import atexit
import ctypes as ct
import os
from pathlib import Path
import sys
import threading

import traci
from traci import constants, main as _main
from traci.connection import Connection
from traci.exceptions import FatalTraCIError, TraCIException
from traci.step import StepListener, StepManager
from traci.storage import Storage

if traci.__version__ != "1.28.0" or "LIBSUMO_AS_TRACI" not in os.environ:
    raise RuntimeError("psim2 requires traci==1.28.0 and LIBSUMO_AS_TRACI=quiet")

_root = Path(__file__).resolve().parents[2]
_path = sys.path[:]
try:
    sys.path.insert(0, str(_root / "tools"))
    from sumo_launcher import prepare as _prepare
except ImportError as exc:
    raise RuntimeError("Cannot load the psim2 launcher") from exc
finally:
    sys.path[:] = _path

PSIM2_INPROCESS = True
_lib = ct.CDLL(str(_root / "psim2/build" / ("libpsim2.dylib" if sys.platform == "darwin" else "libpsim2.so")))
_lib.psim2_start.argtypes = (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_exchange.argtypes = (ct.c_void_p, ct.c_size_t, ct.POINTER(ct.c_void_p), ct.POINTER(ct.c_size_t))
_lib.psim2_finish.argtypes = ()
for _function in (_lib.psim2_start, _lib.psim2_exchange, _lib.psim2_finish):
    _function.restype = ct.c_char_p


def _check(error):
    if error is not None:
        raise FatalTraCIError(error.decode("utf-8", "replace"))


class _MemoryTransport:
    def __init__(self):
        self.pid = os.getpid()
        self.owner = threading.current_thread()
        self.reply = None

    def check_owner(self):
        if self.pid != os.getpid() or self.owner is not threading.current_thread():
            raise FatalTraCIError("psim2 requires its creating process and thread")

    def send(self, message):
        # Connection already encoded the length. Pass the body as a byte
        # string with explicit size, then copy the borrowed bytes immediately.
        data, size = ct.c_void_p(), ct.c_size_t()
        _check(_lib.psim2_exchange(message[4:], len(message) - 4, ct.byref(data), ct.byref(size)))
        self.reply = Storage(ct.string_at(data, size.value))

    def close(self):
        self.reply = None


class _Client(Connection):
    def __init__(self):
        StepManager.__init__(self)
        self._socket = self._process = self._label = None
        self._string = b""
        self._queue = []
        self._lock = threading.Lock()
        self._subscriptionMapping = {}
        for domain in _main.DOMAINS:
            domain._register(self, self._subscriptionMapping)

    def _recvExact(self):
        return self._socket.reply

    def _sendCmd(self, *args, **kwargs):
        if self._socket is None:
            raise FatalTraCIError("No active psim2 session")
        self._socket.check_owner()
        try:
            return super()._sendCmd(*args, **kwargs)
        finally:
            self._queue.clear()
            self._string = b""

    def close(self, wait=True):
        close(wait)


_client = _Client()
_lifecycle = threading.Lock()
for _domain in _main.DOMAINS:
    globals()[_domain._name] = getattr(_client, _domain._name)
getVersion = _client.getVersion
addStepListener = _client.addStepListener
removeStepListener = _client.removeStepListener


def isLibsumo():
    return False


def isLibtraci():
    return False


def hasGUI():
    return False


def isLoaded():
    return _client._socket is not None


def start(cmd, port=None, numRetries=0, label="default", **kwargs):
    if port is not None or label != "default" or kwargs or len(cmd) < 2:
        raise TraCIException("Use start([binary, ...]) with one unlabelled headless session")
    if isLoaded() or not _lifecycle.acquire(blocking=False):
        raise FatalTraCIError("A psim2 session is already active")
    try:
        command = list(map(str, cmd[1:]))
        if any("\0" in arg for arg in command):
            raise ValueError("Null byte in psim2 option")
        args = _prepare(command, embedded=True)
        if not args:
            raise ValueError("Missing simulation options")
        transport = _MemoryTransport()
        argv = (ct.c_char_p * len(args))(*map(os.fsencode, args))
        _check(_lib.psim2_start(len(args), argv))
        _client._socket = transport
    finally:
        _lifecycle.release()
    return getVersion()


def simulationStep(step=0.):
    _client.simulationStep(step)


def close(wait=True):
    if not isLoaded():
        return
    _client._socket.check_owner()
    if not _lifecycle.acquire(blocking=False):
        raise FatalTraCIError("Recursive psim2 close")
    try:
        try:
            for key in list(_client._stepListeners):
                _client.removeStepListener(key)
        finally:
            _client._socket.close()
            _client._socket = None
            StepManager.__init__(_client)
            for result in _client._subscriptionMapping.values():
                result.reset()
            _check(_lib.psim2_finish())
    finally:
        _lifecycle.release()


@atexit.register
def _shutdown():
    transport = _client._socket
    if transport and transport.pid == os.getpid() and transport.owner is threading.current_thread():
        close()


__all__ = [d._name for d in _main.DOMAINS] + [
    "PSIM2_INPROCESS", "constants", "TraCIException", "FatalTraCIError",
    "StepListener", "start", "simulationStep", "getVersion", "close",
    "isLibsumo", "isLibtraci", "isLoaded", "hasGUI", "addStepListener", "removeStepListener",
]
