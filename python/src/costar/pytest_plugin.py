"""pytest fixtures for tests that drive costar sessions.

Installed with the costar package (a ``pytest11`` entry point); without
installing it, load it with ``-p costar.pytest_plugin``.

Options:
  --costar-grpc PATH         the server to start (default: $COSTAR_GRPC, or costar-grpc on PATH)
  --costar-address HOST:PORT use a running server instead
  --costar-images DIR        where firmware images are (repeatable; also $COSTAR_IMAGES)
  --costar-artifacts DIR     what a failing test's sessions leave: trace and pcapng files

Fixtures:
  costar_server   a Client of the server, one per test run
  costar_images   the image directories, as Paths
  costar_session  a factory: costar_session(scenario_file) or
                  costar_session(text=...); its sessions are destroyed after
                  the test

A failing test's report ends with the last trace records of its sessions.
"""
from __future__ import annotations

import os
import re
from pathlib import Path

import pytest

from costar.client import Client, CostarError
from costar.server import Server


def pytest_addoption(parser):
    group = parser.getgroup("costar")
    group.addoption("--costar-grpc", metavar="PATH",
                    help="the costar-grpc server to start (default: $COSTAR_GRPC, or costar-grpc on PATH)")
    group.addoption("--costar-address", metavar="HOST:PORT",
                    help="use a running costar-grpc server instead of starting one")
    group.addoption("--costar-images", metavar="DIR", action="append", default=[],
                    help="a directory of firmware images (repeatable; also $COSTAR_IMAGES, ':'-separated)")
    group.addoption("--costar-artifacts", metavar="DIR",
                    help="write the traces and packets of failing tests' sessions here")


_SESSIONS = pytest.StashKey()  # of a test: those that costar_session made


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    report = (yield).get_result()
    if call.when != "call" or not report.failed:
        return
    for number, session in enumerate(item.stash.get(_SESSIONS, []), 1):
        try:
            # An error of the session's own shows this already.
            if not (call.excinfo.errisinstance(CostarError) and "The trace " in str(call.excinfo.value)):
                report.sections.append((f"costar: {session.name} until {session.now} ns", session.recent()))
            directory = item.config.getoption("costar_artifacts")
            if directory:
                name = re.sub(r"[^\w.-]+", "_", f"{item.name}-{session.name}-{number}")
                Path(directory).mkdir(parents=True, exist_ok=True)
                session.write_trace(Path(directory) / f"{name}.trace")
                session.write_pcap(Path(directory) / f"{name}.pcapng")
        except CostarError as error:  # destroyed by the test, or the server is gone
            report.sections.append((f"costar: {session.name}", f"no trace: {error}"))


@pytest.fixture(scope="session")
def costar_server(pytestconfig):
    """A Client of the costar-grpc server for this test run."""
    address = pytestconfig.getoption("costar_address")
    if address:
        with Client(address) as client:
            yield client
        return
    executable = pytestconfig.getoption("costar_grpc") or os.environ.get("COSTAR_GRPC") or "costar-grpc"
    try:
        server = Server(executable)
    except (FileNotFoundError, CostarError) as error:
        pytest.fail(f"{error} (pass --costar-grpc PATH or --costar-address HOST:PORT)", pytrace=False)
    with server, server.client() as client:
        yield client


@pytest.fixture(scope="session")
def costar_images(pytestconfig):
    """The directories firmware images are looked up in."""
    dirs = list(pytestconfig.getoption("costar_images"))
    dirs += [d for d in os.environ.get("COSTAR_IMAGES", "").split(os.pathsep) if d]
    return [Path(d).resolve() for d in dirs]


@pytest.fixture
def costar_session(request, costar_server, costar_images):
    """Make sessions: costar_session(scenario_file, images=()) or
    costar_session(text=..., images=()), with state= to start from a file with a
    session's state.  They are destroyed after the test."""
    sessions = request.node.stash.setdefault(_SESSIONS, [])

    def create(scenario=None, *, text=None, images=(), state=None):
        session = costar_server.create_session(scenario, text=text, images=[*images, *costar_images], state=state)
        sessions.append(session)
        return session

    yield create
    for session in sessions:
        try:
            session.destroy()
        except CostarError:
            pass  # destroyed by the test
