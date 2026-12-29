"""costar's USB host, with a device written in Python on the other end of the cable."""
import pytest

from costar import PythonPart, UsbError, WaitTimeout, ms

CABLE = """
[[machine]]
name = "toy"
devices = [{ name = "usb", kind = "channel" }]
[[usb]]
name = "pc"
device = "toy.usb"
"""
POWER, RESET, ATTACHED, READY = b"\x01", b"\x02", b"\x11", 0x13
SETUP, OUT, IN, ACK, NAK, STALL = 0x2D, 0xE1, 0x69, 0xD2, 0x5A, 0x1E
DATA = (0xC3, 0x4B)


class Toy(PythonPart):
    """A vendor's device with a bulk endpoint each way: what is written comes back."""

    DEVICE = bytes([18, 1, 0, 2, 0xFF, 0, 0, 64, 0x34, 0x12, 0x78, 0x56, 0, 1, 0, 0, 0, 1])
    CONFIGURATION = bytes([9, 2, 32, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 2, 0xFF, 0, 0, 0,
                           7, 5, 0x81, 2, 64, 0, 0, 7, 5, 0x01, 2, 64, 0, 0])

    def __init__(self):
        self.address = 0
        self.next_address = None
        self.stalled = False
        self.echo = []  # packets to send on endpoint 1
        self.answer = []  # and on endpoint 0
        self.toggles = {}
        self.waited_for = False

    def receive(self, frame, at):
        if frame == POWER:
            self.send(ATTACHED)
        elif frame == RESET:
            self.address, self.toggles = 0, {}
        if frame[0] < 0x14 or frame[1] != self.address:
            return
        pid, endpoint = frame[0], frame[2]
        if pid == SETUP:
            self.request(frame[3:])
            self.send(bytes([ACK, 0]))
        elif pid == OUT:
            if endpoint == 1:
                self.echo.append(frame[4:])
            self.send(bytes([ACK, endpoint]))
            if endpoint == 1 and self.waited_for:
                self.waited_for = False
                self.send(bytes([READY, 0x81]), after=1000)
        elif pid == IN:
            queue = self.echo if endpoint else self.answer
            if self.stalled and not endpoint:
                self.send(bytes([STALL, 0x80]))
            elif queue:
                self.send(bytes([DATA[self.toggles.get(endpoint, 0)], endpoint | 0x80]) + queue[0])
            else:
                self.waited_for = True
                self.send(bytes([NAK, endpoint | 0x80]))
        elif pid == ACK:
            endpoint &= 0x0F
            self.toggles[endpoint] = 1 - self.toggles.get(endpoint, 0)
            (self.echo if endpoint else self.answer).pop(0)
            if endpoint == 0 and self.next_address is not None:
                self.address, self.next_address = self.next_address, None

    def request(self, setup):
        self.toggles[0] = 1
        self.stalled = False
        answers = {(0x80, 6, 1): self.DEVICE, (0x80, 6, 2): self.CONFIGURATION, (0xC0, 1, 0): b"vendor"}
        if setup[:2] == b"\0\5":
            self.next_address = setup[2]
        data = answers.get((setup[0], setup[1], setup[3]), b"")
        self.stalled = bool(setup[0] & 0x80) and not data
        self.answer = [data[:int.from_bytes(setup[6:8], "little")]]


@pytest.fixture
def toy(costar_session):
    session = costar_session(text=CABLE)
    session.attach("toy.usb", Toy())
    return session


def test_a_device_is_found_and_used(toy):
    pc = toy.usb("pc")
    assert pc.state == "none"
    assert pc.wait_configured() == (0x1234, 0x5678)
    assert pc.control(0xC0, 1, length=64) == b"vendor"
    pc.write(1, b"hello")
    assert pc.read(1, 64) == b"hello"
    with pytest.raises(UsbError, match="request c0020000000000100: stall|stall") as error:
        pc.control(0xC0, 2, length=16)
    assert error.value.status == "stall"
    with pytest.raises(UsbError, match="no-device"):
        pc.read(5, 1)
    assert pc.wait_transfer(status="stall").setup[1] == 2
    assert [t.data for t in pc.transfers() if t.endpoint == 1] == [b"hello"]
    with pytest.raises(WaitTimeout, match="USB host pc found no disk"):
        pc.read_blocks(0, timeout=ms(1))


def test_the_cable_can_be_pulled_and_the_bus_suspended(toy):
    pc = toy.usb("pc")
    pc.wait_configured()
    pc.suspend()
    pc.wait_state("suspended")
    pc.resume()
    pc.wait_state("configured", timeout=ms(100))
    pc.unplug()
    pc.wait_state("none", timeout=ms(10))
    pc.plug()
    pc.wait_configured()
    with pytest.raises(WaitTimeout, match="was not failed but configured"):
        pc.wait_state("failed", timeout=ms(5))


def test_a_replay_is_the_same(toy):
    pc = toy.usb("pc")
    pc.wait_configured()
    point = toy.save()
    pc.write(1, b"x")
    first = [str(r) for r in toy.trace()]
    toy.restore(point)
    pc.write(1, b"x")
    assert [str(r) for r in toy.trace()] == first
