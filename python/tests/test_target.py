"""Machines that run a target binary: variables with their types, registers,
functions, and the boards that come with costar."""
import pytest

from costar import CostarError, WaitTimeout, ms, us

from conftest import REPOSITORY


def test_variables_have_their_types(tooling):
    session = tooling()
    session.run_until(ms(1))
    settings = session.read("mcu", "settings")
    assert settings["mode"] == "MODE_RUNNING"
    assert settings["gain"] == 1.5 and settings["scale"] == 0.25
    assert settings["offsets"] == [{"x": 1, "y": -2, "z": 3}, {"x": -4, "y": 5, "z": -6}]
    assert settings["serial"]["bytes"] == [4, 3, 2, 1]
    assert settings["trim"] == -3 and settings["ready"] == 1 and settings["enabled"] is True
    assert settings["name"] == "sensor"
    assert session.read("mcu", "matrix") == [[1, 2, 3], [4, 5, 6]]
    assert session.read("mcu", "current->offsets[1].x") == -4
    variable = session.variable("mcu", "settings.serial.whole")
    assert (variable.value, variable.size) == (0x01020304, 4)
    assert variable.address == session.variable("mcu", "settings").address + 20
    assert session.read_int("mcu", variable.address, 4) == 0x01020304


def test_variables_are_changed_by_their_types(tooling):
    session = tooling()
    session.run_until(ms(1))
    session.set("mcu", "settings.mode", "MODE_FAULT")
    session.set("mcu", "settings.trim", 7)
    session.set("mcu", "settings", {"offsets": {1: {"y": -300}}, "name": "abc", "gain": -2.0})
    session.set("mcu", "matrix[1]", [9, 8, 7])
    session.run_until(ms(3))
    settings = session.read("mcu", "settings")
    assert (settings["mode"], settings["trim"], settings["ready"]) == ("MODE_FAULT", 7, 1)
    assert settings["offsets"] == [{"x": 1, "y": -2, "z": 3}, {"x": -4, "y": -300, "z": -6}]
    assert (settings["name"], settings["gain"]) == ("abc", -2.0)
    shell = session.console("mcu.uart0", prompt="> ", interval=us(250))
    shell.wait_prompt()
    assert shell.command("measure") == f"sum {(1 + 2 + 3 + 9 + 8 + 7) * 10}"  # the firmware sees them too
    for value, error in ((64, OverflowError), ("x", TypeError)):
        with pytest.raises(error, match="settings.trim"):
            session.set("mcu", "settings.trim", value)
    with pytest.raises(CostarError, match="nothing"):
        session.read("mcu", "settings.nothing")


def test_a_bit_field_is_changed_and_nothing_after_it(tooling):
    session = tooling()
    session.run_until(ms(1))
    trim = session.variable("mcu", "settings.trim")  # after it comes a bool
    assert (trim.size, trim.changes(7)) == (1, [(0, bytes([0b001111]))])
    whole = session.variable("mcu", "settings")
    assert whole.changes({"trim": 7}) == [(trim.address - whole.address, bytes([0b001111]))]


def test_functions_are_run_to_and_counted(tooling):
    session = tooling()
    shell = session.console("mcu.uart0", prompt="> ", interval=us(250))
    shell.wait_prompt()
    shell.write_line("measure")
    session.run_to("mcu", "measure")
    registers = session.registers("mcu")
    assert registers["pc"] == session.variable("mcu", "measure").address
    assert registers["a0"] == 10
    session.set_cpu_register("mcu", "a0", 20)
    assert session.run_until_return("mcu") == 420
    assert shell.wait_line("sum").text == "sum 420"

    for _ in range(3):
        shell.write_line("measure")
    assert session.count_calls("mcu", "measure", ms(50)) == 3
    for _ in range(3):
        shell.write_line("measure")
    assert session.run_to("mcu", "measure", hits=2).symbol_hits == 2
    with pytest.raises(WaitTimeout, match=r"did not reach measure 5 times \(only 1\)"):
        session.run_to("mcu", "measure", hits=5, timeout=ms(50))


def test_seek_replays_changes_of_registers(tooling):
    session = tooling()
    shell = session.console("mcu.uart0", prompt="> ", interval=us(250))
    shell.wait_prompt()
    shell.write_line("measure")
    session.run_to("mcu", "measure")
    session.set_cpu_register("mcu", "a0", 20)
    session.run_for(ms(20))
    trace = session.trace()
    assert any(r.label == "mem" and r.device == "cpu.a0" for r in trace)
    branch = session.clone()
    assert branch.trace() == trace
    assert branch.registers("mcu") == session.registers("mcu")
    assert branch.console("mcu.uart0").wait_line("sum").text == "sum 420"


def test_what_an_image_built_for_the_host_has_not(costar_session, scenarios):
    session = costar_session(scenarios / "link_nodes.toml")
    with pytest.raises(CostarError, match="registers"):
        session.registers("initiator")
    assert session.inspect().machines["initiator"].firmware == "host"


def test_shipped_boards_are_found(costar_session):
    # Its image is found in the directory given; nobody says where the board is.
    session = costar_session(text='[[machine]]\nname = "mcu"\nboard = "nucleo_f401re"\nimage = "stm32_boots.elf"\n',
                             images=[REPOSITORY / "tests/target/arm/data"])
    console = session.console("mcu.usart1")
    console.wait_line("boot 1", timeout=ms(20))
    assert session.inspect().machines["mcu"].firmware == "target"
    assert {"sp", "pc", "r0"} <= set(session.registers("mcu"))
    button = session.pin("mcu.gpioc", 13, active_low=True)
    button.pulse(ms(1))  # it resets the chip
    console.wait_line("boot 2", timeout=ms(5))
