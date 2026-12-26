"""Going back to exact points of a run, with everything a test has read."""
import pytest

from costar import ms


def test_a_point_is_restored_as_often_as_wanted(tooling):
    session = tooling()
    shell = session.console("mcu.uart0", prompt="> ")
    shell.wait_prompt()
    session.set("mcu", "ticks", 1000)
    point = session.save()
    answers = []
    for pressed in (0, 1, 0):
        session.restore(point)
        assert session.now == point.now
        if pressed:
            session.pin("mcu.gpio0", 9).pulse(ms(3))
        answers.append((shell.command("ticks"), session.read("mcu", "presses"), session.trace()))
    assert answers[0] == answers[2]
    assert [a[1] for a in answers] == [0, 1, 0]
    assert answers[0][0] in ("ticks 1000", "ticks 1001", "ticks 1002", "ticks 1003")


def test_a_point_of_firmware_built_for_the_host(costar_session, scenarios):
    session = costar_session(scenarios / "link_nodes.toml")
    session.wait_for("got_ping", machine="responder", value=2)
    point = session.save()
    first = session.wait_for("got_pong", machine="initiator", value=2)
    session.run_until(ms(40))
    whole = session.trace()
    session.restore(point)
    assert session.wait_for("got_pong", machine="initiator", value=2) == first
    session.run_until(ms(40))
    assert session.trace() == whole
    with pytest.raises(ValueError, match="another session"):
        session.clone().restore(point)

