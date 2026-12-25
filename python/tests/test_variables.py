"""Tests can look into the firmware's memory by symbol, and change it."""
import sys

import grpc
import pytest

from costar import CostarError, ms

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="images' symbols are read on Linux only")


def test_variables_are_read_and_written_by_name(costar_session, scenarios):
    session = costar_session(scenarios / "link_nodes.toml")
    session.run_until(ms(5))
    assert session.read_int("initiator", "xTickCount") >= 4
    # How many tasks the kernel has made: nothing it does depends on it.
    tasks = session.read_int("initiator", "uxTaskNumber")
    assert tasks > 0
    session.write_variable("initiator", "uxTaskNumber", (tasks + 100).to_bytes(4, "little"))
    assert session.run_until(ms(15)).now == ms(15)
    assert session.read_int("initiator", "uxTaskNumber") == tasks + 100
    assert session.read_int("responder", "uxTaskNumber") < tasks + 100

    # The write is an input: a seek replays it, or goes back to before it.
    session.run_until(ms(20))
    session.seek(ms(7))
    assert session.read_int("initiator", "uxTaskNumber") == tasks + 100
    session.seek(ms(4))
    assert session.read_int("initiator", "uxTaskNumber") == tasks


def test_what_cannot_be_reached_is_an_error(costar_session, scenarios):
    session = costar_session(scenarios / "link_nodes.toml")
    with pytest.raises(CostarError, match="no variable or function") as error:
        session.read_variable("initiator", "no_such_thing")
    assert error.value.code == grpc.StatusCode.INVALID_ARGUMENT
    with pytest.raises(CostarError, match="no breakpoints"):
        session.run_to("initiator", "vTaskDelay")
