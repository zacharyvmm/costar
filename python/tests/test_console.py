"""Talking to a firmware's console, and waiting for what it prints."""
import re

import pytest

from costar import CostarError, WaitTimeout, ms, us

# Between characters typed: the firmware looks at its UART, which keeps 8 of them,
# once a millisecond, and not while it prints.
TYPING = us(250)


@pytest.fixture
def shell(tooling):
    console = tooling().console("mcu.uart0", prompt="> ", interval=TYPING)
    console.wait_prompt()
    return console


def test_commands_return_what_the_shell_printed(shell):
    assert shell.command("measure") == "sum 210"
    assert re.fullmatch(r"ticks \d+", shell.command("ticks"))
    assert shell.command("x") == "unknown: x"


def test_lines_are_waited_for_with_a_pattern(shell):
    shell.write_line("ticks")
    shell.write_line("measure")
    line = shell.wait_line(r"sum (\d+)")  # the ticks before it are skipped
    assert line.match[1] == "210"
    assert 0 < line.at <= shell.session.now
    shell.write_line("ticks")
    shell.write_line("measure")
    ticks, total = shell.wait_lines(r"ticks", re.compile("SUM", re.I))
    assert ticks.at < total.at


def test_text_without_a_line_end_is_seen(shell):
    shell.write("mea")
    shell.write_line("sure")
    assert shell.wait_text(r"sum 2(\d)")[1] == "1"
    assert shell.unread == ""
    shell.wait_text("> ")


def test_a_wait_that_fails_shows_what_was_printed(shell):
    shell.write_line("measure")
    start = shell.session.now
    with pytest.raises(WaitTimeout) as error:
        shell.wait_line("total", timeout=ms(30))
    assert shell.session.now == start + ms(30)
    message = str(error.value)
    assert "no line matching 'total' from mcu.uart0" in message
    assert "'sum 210'" in message
    assert "The trace until" in message and "mcu tx uart0" in message


def test_characters_arrive_at_the_speed_asked_for(shell):
    session = shell.session
    start = session.now
    shell.write("ab", interval=us(500))
    shell.write("c", interval=us(500))
    session.run_for(ms(3))
    times = [r.at - start for r in session.trace() if r.label == "rx" and r.at >= start]
    assert times == [0, us(500), us(1000)]


def test_silence_is_checked(shell):
    shell.flush()
    shell.expect_nothing(ms(20))
    shell.write_line("measure")
    shell.expect_nothing(ms(20), "unknown")
    with pytest.raises(AssertionError, match="printed 'sum 210'"):
        shell.expect_nothing(ms(1), "sum")


def test_the_log_of_firmware_built_for_the_host(costar_session, require_image):
    require_image("freertos_echo.so")
    text = """
[[machine]]
name = "echo"
image = "freertos_echo.so"
devices = [{ name = "uart", kind = "channel", irq = 1 }]
"""
    session = costar_session(text=text)
    uart = session.console("echo.uart")
    uart.write("gr\u00fc\u00dfe\n".encode())  # a character's bytes come apart, and are put together
    assert uart.read_line() == "GR\u00fc\u00dfE"
    log = session.console("echo")
    with pytest.raises(CostarError, match="nobody can type on"):
        log.write("x")
    with pytest.raises(ValueError, match="no channel device 'nothing'"):
        session.console("echo.nothing")


def test_seek_and_clone_take_the_console_along(shell):
    session = shell.session
    shell.write_line("measure")
    branch = session.clone()
    twin = branch.console("mcu.uart0")
    assert twin.wait_line("sum").text == "sum 210"
    assert shell.wait_line("sum").text == "sum 210"
    then = session.now
    shell.write_line("x")
    shell.wait_line("unknown")
    session.seek(then)
    assert shell.unread == ""
    shell.wait_prompt()
