"""What the pytest plugin adds to a failing test's report."""
import os
from pathlib import Path
import subprocess
import sys

TEST = '''
def test_it(costar_session):
    session = costar_session(text='name = "bench"\\n[[machine]]\\nname = "m"\\ndevices = [{ name = "r", kind = "registers" }]\\n')
    session.set_register("m.r", 4, 99)
    session.run_until(1000)
    assert session.inspect().register("m.r", 4) == 98
'''


def test_a_failure_shows_and_keeps_the_trace(costar_server, tmp_path):
    (tmp_path / "test_x.py").write_text(TEST)
    run = subprocess.run(
        [sys.executable, "-m", "pytest", "-p", "costar.pytest_plugin", "-p", "no:cacheprovider", "--rootdir", str(tmp_path),
         "--costar-address", costar_server.address, "--costar-artifacts", str(tmp_path / "left"), str(tmp_path / "test_x.py")],
        capture_output=True, text=True, env={**os.environ, "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1"}, cwd=tmp_path)
    assert run.returncode == 1, run.stdout + run.stderr
    assert "costar: bench until 1000 ns" in run.stdout
    assert "0.000000 ms m set r[4]=99" in run.stdout
    assert (tmp_path / "left/test_it-bench-1.trace").read_text() == "0 m0 set r[4]=99\n"
    assert (tmp_path / "left/test_it-bench-1.pcapng").stat().st_size > 0


def test_shipped_files_are_found(monkeypatch, tmp_path):
    from costar import shipped_files

    monkeypatch.delenv("COSTAR_DATA", raising=False)
    monkeypatch.setenv("PATH", str(tmp_path / "bin"))
    source = Path(__file__).resolve().parents[2]
    assert shipped_files() == [source / "boards", source / "parts"]
    # Installed: beside the programs.
    for directory in ("bin", "share/costar/boards", "share/costar/parts", "own/boards"):
        (tmp_path / directory).mkdir(parents=True)
    program = tmp_path / "bin/costar"
    program.write_text("#!/bin/sh\n")
    program.chmod(0o755)
    assert shipped_files() == [tmp_path / "share/costar/boards", tmp_path / "share/costar/parts"]
    monkeypatch.setenv("COSTAR_DATA", str(tmp_path / "own"))
    assert shipped_files() == [tmp_path / "own/boards"]
