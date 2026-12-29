"""Hooks on a target binary: calls, accesses and interrupts are noted, functions made to
fail; files with a session's state; profiles."""
import json

import pytest

from costar import CostarError, WaitTimeout, ms, us


def shell_of(session):
    shell = session.console("mcu.uart0", prompt="> ", interval=us(250))
    shell.wait_prompt()
    return shell


def test_calls_are_noted_with_their_arguments(tooling):
    session = tooling()
    shell = shell_of(session)
    calls = session.hook("mcu", call="meas*", log_return=True)
    others = session.hook("mcu", call="measure", arguments={"input": 11})
    shell.write_line("measure")
    assert "measure(input=10)" in calls.wait().text
    assert "210" in calls.wait().text
    assert shell.wait_line("sum").text == "sum 210"
    assert len(calls.records()) == 2 and others.records() == []
    with pytest.raises(WaitTimeout, match="did not happen"):
        calls.wait(ms(5))
    calls.remove()
    assert shell.command("measure") == "sum 210"
    assert len(calls.records()) == 2


def test_a_function_is_left_out(tooling):
    session = tooling()
    shell = shell_of(session)
    session.hook("mcu", call="measure", returns=7, skip=1, times=1)
    assert [shell.command("measure") for _ in range(3)] == ["sum 210", "sum 7", "sum 210"]


def test_a_test_decides_what_a_call_returns(tooling):
    session = tooling()
    shell = shell_of(session)
    assert session.call("mcu") is None
    shell.write_line("measure")
    session.run_to("mcu", "measure")
    call = session.call("mcu")
    assert (call.function, call.arguments) == ("measure", (("input", "10"),))
    assert str(call) == "measure(input=10)"
    session.return_from_call("mcu", 99)
    assert shell.wait_line("sum").text == "sum 99"


def test_a_function_of_the_test_is_called(tooling):
    session = tooling()
    shell = shell_of(session)
    seen = []

    def then(record):
        seen.append(session.read("mcu", "ticks"))

    session.hook("mcu", call="measure", then=then)
    branch = session.clone()
    shell.command("measure")
    shell.command("measure")
    assert len(seen) == 2 and seen[0] < seen[1]
    assert branch.console("mcu.uart0", prompt="> ", interval=us(250)).command("measure") == "sum 210"
    assert len(seen) == 2


def test_variables_peripherals_and_registers(tooling):
    session = tooling()
    shell_of(session)
    ticks = session.hook("mcu", watch="ticks", reads=False)
    uart = session.hook("mcu", access="uart0", reads=False, times=3)
    first, second = ticks.wait(), ticks.wait()
    assert us(900) < second.at - first.at < us(1100)
    assert "ticks" in first.text
    session.write("mcu.uart0", "x\n")
    assert "uart0" in uart.wait().text
    with pytest.raises(CostarError, match="nothing_like_it"):
        session.hook("mcu", call="nothing_like_it")
    with pytest.raises(ValueError, match="one of"):
        session.hook("mcu", call="measure", access="uart0")


def test_going_back_takes_hooks_along(tooling):
    session = tooling()
    shell = shell_of(session)
    point = session.save()
    session.run_for(ms(1))
    calls = session.hook("mcu", call="measure", returns=1)
    assert shell.command("measure") == "sum 1"
    session.restore(point)
    assert shell.command("measure") == "sum 210"
    assert calls.records() == []


def test_a_state_goes_on_in_another_session(tooling, tmp_path):
    session = tooling()
    shell_of(session)
    session.set("mcu", "settings.trim", 7)
    file = tmp_path / "here.state"
    session.save_state(file)
    other = tooling(state=file)
    assert other.now == session.now
    session.run_for(ms(20))
    other.run_for(ms(20))
    assert other.read("mcu", "settings.trim") == 7  # an input that was still to come
    assert session.read("mcu", "ticks") == other.read("mcu", "ticks")


def test_hooks_of_a_state_and_a_clone_keep_their_names(tooling, tmp_path):
    session = tooling()
    shell_of(session)
    first = session.hook("mcu", call="measure")
    file = tmp_path / "hooked.state"
    session.save_state(file)
    # Each of these has the first hook, which nobody here holds, and gets one more.
    for other in (tooling(state=file), session.clone()):
        shell = other.console("mcu.uart0", prompt="> ", interval=us(250))
        second = other.hook("mcu", call="measure")
        assert second.name != first.name
        assert shell.command("measure") == "sum 210"
        assert len(second.records()) == 1
        assert sum("measure" in record.text for record in other.trace() if record.label == "hook") == 2
        second.remove()
        assert shell.command("measure") == "sum 210"
        assert len(second.records()) == 1
        assert sum("measure" in record.text for record in other.trace() if record.label == "hook") == 3


def test_a_profile_says_where_the_time_goes(tooling, tmp_path):
    session = tooling()
    shell = shell_of(session)
    stacks, timeline, report = (tmp_path / name for name in ("p.folded", "p.json", "p.txt"))
    session.start_profile(stacks, timeline, report)
    assert shell.command("measure") == "sum 210"
    with pytest.raises(CostarError):
        session.seek(0)
    session.stop_profile()
    lines = dict(line.rsplit(" ", 1) for line in stacks.read_text().splitlines())
    assert any("measure" in stack for stack in lines)
    assert all(int(time) > 0 for time in lines.values())
    events = json.loads(timeline.read_text())
    events = events if isinstance(events, list) else events["traceEvents"]
    assert any(event.get("name") == "measure" for event in events)
    assert "measure" in report.read_text()
    session.seek(ms(1))
