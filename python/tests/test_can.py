"""CAN frames, ISO-TP and UDS, against ECUs written in Python and byte by byte."""
import pytest

from costar import CanFrame, IsoTpError, IsoTpLink, IsoTpPart, NegativeResponse, UdsClient, UdsError, WaitTimeout, ms
from costar.isotp import IsoTp, IsoTpConfig
from costar.uds import EXTENDED_SESSION

BUS = """
[[machine]]
name = "tester"
devices = [{ name = "can", kind = "channel" }]
[[machine]]
name = "ecu"
devices = [{ name = "can", kind = "channel" }]
[[wire]]
endpoints = ["tester.can", "ecu.can"]
protocol = "can"
bits_per_second = 500000
shared_medium = true
"""
TESTER, ECU = 0x7E0, 0x7E8


@pytest.fixture
def bus(costar_session):
    return costar_session(text=BUS)


def test_frames_are_sent_and_received(bus):
    tester, ecu = bus.can("tester.can"), bus.can("ecu.can")
    tester.send(0x123, b"\1\2")
    tester.send(CanFrame(0x1ABCDEF0, b"abc", extended=True))
    tester.send(CanFrame(0x55, remote=True, length=4))
    tester.send(CanFrame(0x56, bytes(12), fd=True, bit_rate_switch=True))
    assert ecu.receive() == CanFrame(0x123, b"\1\2")
    assert str(ecu.receive(0x55)) == "055 [remote, 4 bytes]"  # past the one before
    assert ecu.receive() == CanFrame(0x56, bytes(12), fd=True, bit_rate_switch=True)
    with pytest.raises(WaitTimeout, match="no CAN frame 0x99 at ecu.can by"):
        ecu.receive(0x99, timeout=ms(1))
    for wrong in ({"id": 0x800}, {"id": 1, "data": bytes(9)}, {"id": 1, "data": bytes(13), "fd": True}):
        with pytest.raises(ValueError):
            CanFrame(**wrong)


def frames_of(session, machine):
    """What a machine sent, as text: identifier and data."""
    return [str(CanFrame.decode(r.data)) for r in session.trace() if r.label == "tx" and r.machine == machine]


def test_iso_tp_segments_a_message(bus):
    class Echo(IsoTpPart):
        def answer(self, message):
            return message[:3]

    ecu = bus.attach("ecu.can", Echo(ECU, TESTER, block_size=2, separation_time=ms(1)))
    link = IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU)
    assert link.request(bytes(range(30))) == bytes([0, 1, 2])
    assert ecu.requests == [bytes(range(30))]
    # ISO 15765-2: a first frame, and consecutive ones in blocks of two.
    assert frames_of(bus, "tester") == [
        "7e0 [10 1e 00 01 02 03 04 05]", "7e0 [21 06 07 08 09 0a 0b 0c]", "7e0 [22 0d 0e 0f 10 11 12 13]",
        "7e0 [23 14 15 16 17 18 19 1a]", "7e0 [24 1b 1c 1d cc cc cc cc]"]
    assert frames_of(bus, "ecu") == ["7e8 [30 02 01 cc cc cc cc cc]"] * 2 + ["7e8 [03 00 01 02 cc cc cc cc]"]
    sent = [r.at for r in bus.trace() if r.label == "tx" and r.machine == "tester"]
    assert sent[2] - sent[1] >= ms(1) and sent[4] - sent[3] >= ms(1)


def test_iso_tp_answers_can_be_long_too(bus):
    class Big(IsoTpPart):
        def answer(self, message):
            return bytes(i & 0xFF for i in range(int.from_bytes(message, "big")))

    bus.attach("ecu.can", Big(ECU, TESTER))
    link = IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU, block_size=8)
    for length in (7, 8, 62, 4100):  # the last needs a long first frame
        answer = link.request(length.to_bytes(2, "big"), timeout=ms(3000))
        assert answer == bytes(i & 0xFF for i in range(length)), length


def test_iso_tp_over_can_fd(bus):
    class Echo(IsoTpPart):
        def answer(self, message):
            return message

    bus.attach("ecu.can", Echo(ECU, TESTER, fd=True))
    link = IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU, fd=True)
    for length in (7, 8, 62, 63, 200):
        assert link.request(bytes(length)) == bytes(length)


def test_iso_tp_errors_are_told(bus):
    link = IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU)
    ecu = bus.can("ecu.can")
    with pytest.raises(IsoTpError, match="flow control"):
        link.send(bytes(20))  # nobody answers
    assert bus.now >= ms(1000)
    # An answer with a consecutive frame missing.
    ecu.send(ECU, bytes([0x10, 20]) + bytes(6), at=bus.now + ms(1))
    ecu.send(ECU, bytes([0x22]) + bytes(7), at=bus.now + ms(2))
    with pytest.raises(IsoTpError, match="consecutive frame 2 from 0x7e8, not 1"):
        link.receive()
    with pytest.raises(WaitTimeout, match="no ISO-TP message from 0x7e8"):
        link.receive(timeout=ms(5))


def test_iso_tp_flow_control():
    # The protocol alone: "wait", then "go on", then a refusal.
    protocol = IsoTp(IsoTpConfig(TESTER, ECU))
    (first,) = protocol.send(bytes(40), 0)
    assert first.data[:2] == b"\x10\x28"
    assert protocol.receive(CanFrame(ECU, b"\x31\0\0"), ms(1)) == []
    assert len(protocol.receive(CanFrame(ECU, b"\x30\2\0"), ms(2))) == 2
    with pytest.raises(IsoTpError):
        protocol.receive(CanFrame(ECU, b"\x32\0\0"), ms(3))


class Ecu(IsoTpPart):
    """A few UDS services, as ISO 14229-1 has them."""

    data = {0xF190: b"COSTAR0123456789X"}
    unlocked = False
    memory = b""

    def answer(self, message):
        service, rest = message[0], message[1:]
        if service == 0x10:
            return bytes([0x50, rest[0]]) + (100).to_bytes(2, "big") + (200).to_bytes(2, "big")
        if service == 0x22:
            identifier = int.from_bytes(rest, "big")
            if identifier not in self.data:
                return bytes([0x7F, 0x22, 0x31])
            return b"\x62" + rest + self.data[identifier]
        if service == 0x2E:
            if not self.unlocked:
                return bytes([0x7F, 0x2E, 0x33])
            self.data = {**self.data, int.from_bytes(rest[:2], "big"): rest[2:]}
            return b"\x6e" + rest[:2]
        if service == 0x27:
            if rest[0] == 1:
                return b"\x67\1\x12\x34"
            self.unlocked = rest[1:] == b"\x34\x12"
            return b"\x67\2" if self.unlocked else bytes([0x7F, 0x27, 0x35])
        if service == 0x19:
            return b"\x59\2\xff" + bytes([0x01, 0x23, 0x45, 0x09, 0xC1, 0x00, 0x00, 0x08])
        if service == 0x31:
            self.reply(bytes([0x7F, 0x31, 0x78]))  # it takes a while
            self.session.at(self.session.now + ms(300), self.done)
            return None
        if service == 0x34:
            return b"\x74\x20\x00\x0a"
        if service == 0x36:
            self.memory += rest[1:]
            return b"\x76" + rest[:1]
        if service in (0x37, 0x14, 0x3E, 0x11, 0x85):
            return bytes([service + 0x40]) + rest[:1]
        return bytes([0x7F, service, 0x11])

    def done(self):
        self.reply(b"\x71\1\2\3\0")


def test_uds_services(bus):
    ecu = bus.attach("ecu.can", Ecu(ECU, TESTER))
    client = UdsClient(IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU))
    client.change_session(EXTENDED_SESSION)
    assert (client.timeout, client.pending_timeout) == (ms(100), ms(2000))
    assert client.read_data(0xF190) == b"COSTAR0123456789X"
    with pytest.raises(NegativeResponse, match=r"service 0x22 refused: request out of range \(0x31\)") as error:
        client.read_data(0x1234)
    assert error.value.reason == 0x31
    with pytest.raises(NegativeResponse, match="security access denied"):
        client.write_data(0x0100, b"\1")
    with pytest.raises(NegativeResponse, match="invalid key"):
        client.unlock(lambda seed: b"\0\0")
    client.unlock(lambda seed: seed[::-1])
    client.write_data(0x0100, b"\1\2\3")
    assert client.read_data(0x0100) == b"\1\2\3"
    assert [str(code) for code in client.read_trouble_codes()] == ["P0123-45", "U0100-00"]
    before = bus.now
    assert client.start_routine(0x0203) == b"\0"  # after a "response pending"
    assert bus.now - before >= ms(300)
    client.download(0x0800_0000, bytes(range(20)))
    assert ecu.memory == bytes(range(20))
    client.tester_present()
    client.clear_trouble_codes()
    client.reset()
    with pytest.raises(NegativeResponse, match="service not supported"):
        client.read_memory(0, 4)
    with pytest.raises(UdsError):
        client.stop_routine(0x0999)  # it answers for another


def test_uds_waits_no_longer_than_the_ecu_may_take(bus):
    client = UdsClient(IsoTpLink(bus.can("tester.can"), tx_id=TESTER, rx_id=ECU), timeout=ms(50))
    with pytest.raises(WaitTimeout):
        client.read_data(0xF190)
    assert ms(50) <= bus.now < ms(51)


def test_an_ecu_has_one_timer_at_a_time():
    class Clock:  # what a part needs of a session
        now = 0

        def __init__(self):
            self.timers = []

        def at(self, time, function):
            self.timers.append((time, function))

        def send(self, endpoint, frame, *, at=0):
            pass

    ecu = IsoTpPart(tx_id=0x7E8, rx_id=0x7E0)
    clock = Clock()
    ecu.attached(clock, "ecu.can")
    ecu.receive(CanFrame(0x7E0, bytes([0x1F, 0xFF]) + bytes(6)).encode(), 0)
    for number in range(1, 400):  # each frame puts off the time-out
        clock.now += ms(10)
        ecu.receive(CanFrame(0x7E0, bytes([0x20 | number & 15]) + bytes(7)).encode(), clock.now)
        due = [timer for timer in clock.timers if timer[0] <= clock.now]
        clock.timers = [timer for timer in clock.timers if timer[0] > clock.now]
        for _, function in due:
            function()
    assert not ecu.errors
    assert len(clock.timers) <= 100  # a second's, not more and more of them
