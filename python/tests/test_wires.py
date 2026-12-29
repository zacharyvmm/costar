"""Pins on wires, a CAN controller's errors, and a UART's line."""
import pytest

from costar import CanFrame, WaitTimeout, ms, us

PINS = """
[[machine]]
name = "a"
devices = [{ name = "gpio", kind = "registers" }]
[[machine]]
name = "b"
devices = [{ name = "gpio", kind = "registers" }]
[[gpio]]
from = "a.gpio.3"
to = "b.gpio.5"
delay_us = 7
"""


def test_an_edge_on_a_wire_is_waited_for(costar_session):
    session = costar_session(text=PINS)
    # What a machine without firmware drives, its registers say.
    session.set_register("a.gpio", 1, 1 << 3, at=ms(1))
    session.set_register("a.gpio", 1, 0, at=ms(2))
    pin = session.pin("b.gpio", 5)
    assert pin.wait_input_edge().at == ms(1) + us(7)
    assert not pin.wait_input_edge().level
    with pytest.raises(WaitTimeout, match="what drives pin 5 of b.gpio did not change"):
        pin.wait_input_edge(timeout=ms(1))


def test_a_uart_hears_what_is_wrong_with_its_line(costar_session):
    session = costar_session(text="""
[[machine]]
name = "a"
devices = [{ name = "uart", kind = "channel" }]
""")
    session.deliver("a.uart", b"x", line=["noise", "framing"])
    session.run_for(us(1))
    assert [str(r) for r in session.trace() if r.label == "line"] == ["0 m0 line uart framing noise"]
    with pytest.raises(ValueError, match="line must be of"):
        session.send("a.uart", b"x", line="static")


BUS = """
[[machine]]
name = "a"
devices = [{ name = "can", kind = "channel" }]
[[machine]]
name = "b"
devices = [{ name = "can", kind = "channel" }]
[[can]]
endpoints = ["a.can", "b.can"]
bits_per_second = 500000
faults = [{ kind = "corrupt", until_ms = 100 }]
"""
JOIN, OFFER = 1 << 28, 3 << 28  # include/costar_can.h


def test_a_can_controllers_state_is_waited_for(costar_session):
    session = costar_session(text=BUS)
    a = session.can("a.can")
    for machine in "ab":
        session._input(f"{machine}.can", 0, send=(500_000).to_bytes(4, "big") + bytes(5), flags=JOIN)
    session._input("a.can", 0, send=CanFrame(0x123).encode(), flags=OFFER)
    with pytest.raises(WaitTimeout, match="no bus-off CAN controller at a.can by"):
        a.wait_state("bus-off", timeout=us(100))
    passive = a.wait_state("passive")
    assert passive.tec == 128 and passive.error.startswith("bit")
    assert a.wait_state("bus-off").at > passive.at
    assert len(a.errors()) == 32
    with pytest.raises(ValueError, match="state must be one of"):
        a.wait_state("off")
