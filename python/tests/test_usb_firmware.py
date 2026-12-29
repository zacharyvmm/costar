"""Other people's USB firmware, unmodified, on boards from boards/: Zephyr's samples and
TinyUSB's examples, against costar's host.

COSTAR_USB_FIRMWARE names a directory with the ELF files, <name>.elf, that
docs/ARCHITECTURE.md says how to build; what isn't there is skipped."""
import os
from pathlib import Path

import pytest

from costar import ms, seconds, us

DISCO, NRF, F429 = ("stm32f4_disco", "usb_otg_fs"), ("nrf52840dk", "usbd"), ("nucleo_f429zi", "usb_otg_fs")
CONSOLES = {"stm32f4_disco": "usart2", "nrf52840dk": "uart0", "nucleo_f429zi": "usart3"}


@pytest.fixture
def plugged(costar_session):
    """A session with a board that runs <name>.elf, and its host."""

    def create(name, board, extra=""):
        directory = os.environ.get("COSTAR_USB_FIRMWARE")
        if not directory or not (Path(directory) / f"{name}.elf").is_file():
            pytest.skip(f"no {name}.elf in COSTAR_USB_FIRMWARE")
        model, controller = board
        session = costar_session(images=[directory], text=f"""
[[machine]]
name = "mcu"
board = "{model}"
image = "{name}.elf"
[[usb]]
name = "pc"
device = "mcu.{controller}"
{extra}
""")
        return session, session.usb("pc")

    return create


def no_warnings(session):
    assert [str(r) for r in session.trace() if r.label in ("warning", "unsupported")] == []


@pytest.mark.parametrize("name, board", [("cdc-disco", DISCO), ("cdc-nrf", NRF), ("cdc-dwc2", F429)])
def test_zephyrs_serial_port_echoes(plugged, name, board):
    session, pc = plugged(name, board)
    assert pc.wait_configured(timeout=seconds(3))[0] == 0x2FE3
    session.console(f"mcu.{CONSOLES[board[0]]}").wait_line("DTR set", timeout=seconds(3))
    session.run_for(ms(200))
    sent = bytes(range(33, 127)) * 5
    session.deliver("pc.tty", sent)
    session.run_for(ms(100))
    received = b"".join(r.data for r in session.trace() if r.label == "tx" and r.machine == "pc" and r.device == "tty")
    assert received.endswith(sent)
    no_warnings(session)


@pytest.mark.parametrize("name, board", [("cdc-disco", DISCO), ("cdc-nrf", NRF)])
def test_nothing_is_lost_on_a_bad_cable(plugged, name, board):
    session, pc = plugged(name, board, 'seed = 5\nfaults = [{ kind = "corrupt", probability = 0.02, from_ms = 1500 }]')
    pc.wait_configured(timeout=seconds(1))
    session.run_until(ms(1600))
    start, sent = len(session.trace()), b""
    for n in range(50):
        piece = b"%02d " % n
        session.deliver("pc.tty", piece)
        session.run_for(ms(5))
        sent += piece
    session.run_for(ms(500))
    records = session.trace(start)
    assert b"".join(r.data for r in records if r.label == "tx" and r.machine == "pc" and r.device == "tty") == sent
    assert [r for r in records if r.label == "drop"]


@pytest.mark.parametrize("name, board, button, active_low",
                         [("mouse-disco", DISCO, ("gpioa", 0), False), ("mouse-nrf", NRF, ("gpio0", 11), True)])
def test_zephyrs_mouse_reports_its_button(plugged, name, board, button, active_low):
    session, pc = plugged(name, board)
    pin = session.pin(f"mcu.{button[0]}", button[1], active_low=active_low)
    pin.drive(False)
    pc.wait_configured(timeout=seconds(3))
    session.run_for(ms(100))
    pin.pulse(ms(100))
    assert pc.wait_report(timeout=ms(200))[0] == 1
    assert pc.wait_report(timeout=ms(200))[0] == 0
    no_warnings(session)


@pytest.mark.parametrize("name, board, blocks", [("mass-f429", F429, 192), ("mass-nrf", NRF, 256)])
def test_zephyrs_disk_is_written_and_read(plugged, name, board, blocks):
    session, pc = plugged(name, board)
    pc.wait_configured(timeout=seconds(3))
    block = bytes(n * 5 & 0xFF for n in range(1024))
    pc.write_blocks(7, block)
    assert pc.disk_size == (blocks, 512)
    assert pc.read_blocks(7, 2) == block
    with pytest.raises(Exception, match="sense|failed"):
        pc.read_blocks(500)
    assert pc.read_blocks(8) == block[512:]
    no_warnings(session)


@pytest.mark.parametrize("name, board", [("console-disco", DISCO), ("console-nrf", NRF)])
def test_zephyrs_console_over_usb(plugged, name, board):
    session, pc = plugged(name, board)
    assert pc.console().wait_line("Hello World!", timeout=seconds(5)).text == "Hello World! arm"
    no_warnings(session)


@pytest.mark.parametrize("name, board", [("testusb-disco", DISCO), ("testusb-nrf", NRF)])
def test_zephyrs_loopback_function(plugged, name, board):
    session, pc = plugged(name, board)
    pc.wait_configured(timeout=seconds(3))
    # Vendor requests that store and return data, which Linux's testusb uses too.
    pc.control(0x40, 0x5B, data=bytes(range(200)))
    assert pc.control(0xC0, 0x5C, length=200) == bytes(range(200))
    no_warnings(session)


@pytest.mark.parametrize("name, board", [("cdc-disco", DISCO), ("cdc-nrf", NRF)])
def test_clones_and_seeks_change_nothing(plugged, name, board):
    session, pc = plugged(name, board)
    pc.wait_configured(timeout=seconds(3))
    start = session.now
    session.deliver("pc.tty", b"some text " * 20, at=start + ms(50))
    session.run_until(start + ms(50) + us(300))  # in the middle of the transfers
    twin = session.clone()
    twin.run_until(start + ms(80))
    session.run_until(start + ms(80))
    whole = [str(r) for r in session.trace()]
    assert [str(r) for r in twin.trace()] == whole
    session.seek(start + ms(50) + us(500))
    session.run_until(start + ms(80))
    assert [str(r) for r in session.trace()] == whole


def test_suspend_reaches_the_firmware(plugged):
    session, pc = plugged("cdc-disco", DISCO)
    pc.wait_configured(timeout=seconds(3))
    console = session.console("mcu.usart2")
    pc.suspend()
    console.wait_line("[Ss]uspend", timeout=seconds(2))  # the log waits a second
    pc.resume()
    console.wait_line("[Rr]esume", timeout=seconds(2))
    session.deliver("pc.tty", b"awake", at=session.now + ms(300))
    session.run_for(ms(400))
    assert any(r.label == "tx" and r.machine == "pc" and r.data == b"awake" for r in session.trace())
    pc.unplug()
    pc.wait_state("none", timeout=ms(50))
    pc.plug()
    pc.wait_configured(timeout=seconds(1))


def test_tinyusbs_serial_port_and_disk(plugged):
    session, pc = plugged("tu-cdc_msc-0", DISCO)
    pc.wait_configured(timeout=seconds(3))
    assert pc.read_blocks(3).startswith(b"This is tinyusb's MassStorage Class demo.")
    assert pc.disk_size == (16, 512)
    pc.write_blocks(5, b"\xA5" * 512)
    assert pc.read_blocks(5) == b"\xA5" * 512
    console = pc.console()
    session.run_for(ms(100))
    session.deliver("pc.tty", b"hello")
    console.wait_text("hello", timeout=ms(100))
    no_warnings(session)


def test_tinyusb_on_the_high_speed_core(plugged):
    session, pc = plugged("tu-cdc_msc-1", ("stm32f4_disco", "usb_otg_hs"))
    pc.wait_configured(timeout=seconds(3))
    assert pc.read_blocks(3).startswith(b"This is tinyusb's MassStorage Class demo.")


def test_tinyusbs_keyboard(plugged):
    session, pc = plugged("tu-hid_composite-0", DISCO)
    pc.wait_configured(timeout=seconds(3))
    session.run_for(ms(50))
    session.pin("mcu.gpioa", 0).pulse(ms(100))
    assert pc.wait_report(timeout=ms(200))[0] == 1  # REPORT_ID_KEYBOARD
    no_warnings(session)


def test_tinyusb_stalls_an_unknown_request(plugged):
    session, pc = plugged("tu-webusb_serial-0", DISCO)
    pc.wait_configured(timeout=seconds(3))
    with pytest.raises(Exception, match="stall"):
        pc.control(0xC0, 0x99, length=4)
    # Microsoft OS 2.0 descriptors, by the vendor code that its BOS descriptor names.
    assert len(pc.control(0xC0, 2, index=7, length=256)) > 10
    no_warnings(session)
