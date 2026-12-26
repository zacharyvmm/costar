"""Parts written in Python, and what I2C and SPI controllers did."""
import pytest

from costar import (CostarError, I2cBus, I2cExpected, PythonPart, RegisterPart, SpiBus, SpiExpected, SpiPart, WaitTimeout, ms,
                    us)

BUS = """
[[machine]]
name = "mcu"
devices = [{ name = "bus", kind = "channel" }]
[[machine]]
name = "board"
devices = [{ name = "bus", kind = "channel" }, { name = "climate", kind = "registers" }]
[[wire]]
endpoints = ["mcu.bus", "board.bus"]
latency_us = 100
"""


def i2c_request(address, *messages, tag=1):
    """What an I2C controller sends: messages are bytes to write, or how many to read."""
    out = address.to_bytes(2, "big") + bytes([tag])
    for i, message in enumerate(messages):
        read = isinstance(message, int)
        flags = (1 if read else 0) | (2 if i == len(messages) - 1 else 0) | (4 if i else 0)
        length = message if read else len(message)
        out += bytes([flags]) + length.to_bytes(2, "big") + (b"" if read else message)
    return out


def spi_request(data, wanted=None, *, chip_select=0, flags=3, tag=1):
    wanted = len(data) if wanted is None else wanted
    return bytes([chip_select, tag, flags]) + len(data).to_bytes(2, "big") + wanted.to_bytes(2, "big") + data


def test_a_sensor_in_python(costar_session):
    session = costar_session(text=BUS)
    sensor = RegisterPart({0: 0x1900, 1: 0x60A0}, register_bytes=2, auto_increment=False)
    session.attach("board.bus", I2cBus({0x48: sensor}))
    monitor = session.i2c("mcu.bus")
    session.send("mcu.bus", i2c_request(0x48, b"\0", 2))
    seen = monitor.wait(0x48, timeout=ms(1))
    assert (seen.at, seen.written, seen.read, seen.acknowledged) == (0, b"\0", b"\x19\0", True)
    assert session.now == us(200)  # there and back
    session.send("mcu.bus", i2c_request(0x48, b"\1\x12\x34"))
    session.send("mcu.bus", i2c_request(0x49, 1), at=ms(1))
    session.send("mcu.bus", i2c_request(0x48, b"\1", 2), at=ms(2))
    monitor.expect(I2cExpected(0x48, written=b"\1\x12\x34"), I2cExpected(0x49, acknowledged=False),
                   I2cExpected(0x48, read=b"\x12\x34"), timeout=ms(5))
    with session.client.create_session(text=BUS) as other, pytest.raises(CostarError, match="has a part already"):
        other.attach("board.bus", I2cBus({}))
        other.attach("board.bus", I2cBus({}))


def test_what_was_expected_and_what_came(costar_session):
    session = costar_session(text=BUS)
    session.attach("board.bus", I2cBus({0x48: RegisterPart({0: 7})}))
    monitor = session.i2c("mcu.bus")
    session.send("mcu.bus", i2c_request(0x48, b"\0", 1))
    with pytest.raises(AssertionError, match="should have address 0x48, read 08, and was 0x48 write 00 read 07"):
        monitor.expect(I2cExpected(0x48, read=b"\x08"), timeout=ms(1))
    session.send("mcu.bus", i2c_request(0x48, b"\0", 1))
    with pytest.raises(WaitTimeout, match=r"(?s)no transaction with address 0x50 by .* It had:\n.*0x48 write 00 read 07"):
        monitor.wait(0x50, timeout=ms(1))


class Memory(SpiPart):
    """0x03 and an address read it; 0x02 and an address write it."""

    def __init__(self):
        self.data = bytearray(range(16))

    def select(self):
        self.received = []

    def exchange(self, byte):
        self.received.append(byte)
        if len(self.received) < 3:
            return 0xFF
        at = (self.received[1] + len(self.received) - 3) % len(self.data)
        if self.received[0] == 2:
            self.data[at] = byte
        return self.data[at]


def test_a_memory_on_spi(costar_session):
    session = costar_session(text=BUS)
    session.attach("board.bus", SpiBus({1: Memory()}))
    monitor = session.spi("mcu.bus")
    session.send("mcu.bus", spi_request(b"\2\4\xaa\xbb", chip_select=1))
    # A transaction in two parts, chip select held in between.
    session.send("mcu.bus", spi_request(b"\3\3", 0, chip_select=1, flags=1), at=ms(1))
    session.send("mcu.bus", spi_request(bytes(4), chip_select=1, flags=2), at=ms(2))
    write, read = monitor.expect(SpiExpected(1, command=b"\2"), SpiExpected(1, received=b"\3\xaa\xbb\6"), timeout=ms(5))
    assert write.sent == b"\2\4\xaa\xbb"
    assert read.sent == b"\3\3\0\0\0\0" and read.at == ms(1)


def test_parts_come_back_with_the_session(costar_session):
    session = costar_session(text=BUS)
    part = RegisterPart({0: 0})
    session.attach("board.bus", I2cBus({0x20: part}))
    monitor = session.i2c("mcu.bus")

    def write(value):
        session.send("mcu.bus", i2c_request(0x20, bytes([0, value])))
        monitor.wait(0x20)

    def read(of):
        of.send("mcu.bus", i2c_request(0x20, b"\0", 1))
        return of.i2c("mcu.bus").wait(0x20, written=b"\0").read[0]

    write(5)
    point = session.save()
    trace = session.trace()
    write(6)
    branch = session.clone()
    write(7)
    assert (read(session), read(branch)) == (7, 6)
    session.restore(point)
    assert session.trace() == trace
    assert read(session) == 5
    # A replay needs no part: its answers are inputs.
    end = session.now
    whole = session.trace()
    session.seek(end)
    assert session.trace() == whole


def test_time_of_a_parts_own(costar_session):
    class Clock(PythonPart):
        """Sends a frame every 3 ms, once asked to."""

        ticks = 0

        def receive(self, frame, at):
            self.tick()

        def tick(self):
            self.ticks += 1
            self.send(bytes([self.ticks]))
            self.session.at(self.session.now + ms(3), self.tick)

    session = costar_session(text=BUS)
    session.attach("board.bus", Clock())
    session.send("mcu.bus", b"go", at=ms(1))
    session.run_until(ms(8))
    arrived = [(r.at, r.data) for r in session.trace() if r.label == "rx" and r.machine == "mcu"]
    assert arrived == [(ms(1.2), b"\1"), (ms(4.2), b"\2"), (ms(7.2), b"\3")]
    branch = session.clone()  # with the part, and what it waits for
    for each in (session, branch):
        each.run_until(ms(11))
        assert len([r for r in each.trace() if r.label == "rx" and r.machine == "mcu"]) == 4
    with pytest.raises(CostarError, match="use run_until"):
        session.run(None)


def test_a_shipped_part_needs_no_code(costar_session):
    session = costar_session(text=BUS + """
[[model]]
type = "part"
part = "tmp112"
bus = "board.bus"
address = 0x48
device = "board.climate"
""")
    session.set_register("board.climate", 0, 21_500)
    session.run_until(ms(300))
    session.send("mcu.bus", i2c_request(0x48, b"\0", 2))
    assert session.i2c("mcu.bus").wait(0x48).read == (344 << 4).to_bytes(2, "big")  # 21.5 degrees in sixteenths
