"""A Python client for costar's gRPC API, and a pytest plugin.

    with costar.Server("build/costar-grpc") as server, server.client() as client:
        session = client.create_session("tests/scenarios/link_nodes.toml", images=["build/firmware"])
        record = session.wait_for("got_ping", machine="responder", timeout=costar.ms(50))
        session.run_until(costar.ms(30))

The firmware's console, pins, buses and variables have helpers: session.console(),
pin(), i2c(), can(), read() and others.  Parts written in Python are in
costar.parts, ISO-TP and UDS in costar.isotp and costar.uds.

Times are integers in nanoseconds of virtual time; ``us()``, ``ms()`` and
``seconds()`` convert.  See the README's "Scripted tests in Python" and
docs/ARCHITECTURE.md §10.
"""
import pkgutil

# The generated costar.v1 stubs may live in another directory on sys.path (a
# CMake build's python/ directory) than the rest of the package.
__path__ = pkgutil.extend_path(__path__, __name__)

from costar.client import (  # noqa: E402
    Call,
    Client,
    CostarError,
    Device,
    ExpectationFailed,
    Hook,
    Machine,
    PlantStep,
    Record,
    SavePoint,
    Session,
    Snapshot,
    Status,
    Thread,
    WaitTimeout,
    ms,
    seconds,
    us,
)
from costar.buses import (  # noqa: E402
    CanChannel,
    CanState,
    FrameReader,
    I2cExpected,
    I2cMonitor,
    I2cTransaction,
    SpiExpected,
    SpiMonitor,
    SpiTransaction,
)
from costar.can import CanFrame  # noqa: E402
from costar.console import Console, Line  # noqa: E402
from costar.isotp import IsoTpError, IsoTpLink  # noqa: E402
from costar.parts import I2cBus, I2cPart, IsoTpPart, PythonPart, RegisterPart, SpiBus, SpiPart  # noqa: E402
from costar.pins import Edge, Pin, PwmChannel, Waveform  # noqa: E402
from costar.recording import Column  # noqa: E402
from costar.server import Server, shipped_files  # noqa: E402
from costar.uds import NegativeResponse, TroubleCode, UdsClient, UdsError  # noqa: E402
from costar.usb import UsbError, UsbHost, UsbTransfer  # noqa: E402
from costar.values import Variable  # noqa: E402

__all__ = [
    "Call",
    "CanChannel",
    "CanFrame",
    "CanState",
    "Client",
    "Column",
    "Console",
    "CostarError",
    "Device",
    "Edge",
    "ExpectationFailed",
    "FrameReader",
    "Hook",
    "I2cBus",
    "I2cExpected",
    "I2cMonitor",
    "I2cPart",
    "I2cTransaction",
    "IsoTpError",
    "IsoTpLink",
    "IsoTpPart",
    "Line",
    "Machine",
    "NegativeResponse",
    "Pin",
    "PlantStep",
    "PwmChannel",
    "PythonPart",
    "Record",
    "RegisterPart",
    "SavePoint",
    "Server",
    "Session",
    "Snapshot",
    "SpiBus",
    "SpiExpected",
    "SpiMonitor",
    "SpiPart",
    "SpiTransaction",
    "Status",
    "Thread",
    "TroubleCode",
    "UdsClient",
    "UdsError",
    "UsbError",
    "UsbHost",
    "UsbTransfer",
    "Variable",
    "WaitTimeout",
    "Waveform",
    "ms",
    "seconds",
    "shipped_files",
    "us",
]
