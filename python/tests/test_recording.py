"""Recorded data played in, and files written out."""
import struct

import pytest

from costar import Column, ms, seconds, us

BOARD = '[[machine]]\nname = "board"\ndevices = [{ name = "adc", kind = "registers" }]\n'


def test_a_csv_file_is_played_into_registers(costar_session, tmp_path):
    file = tmp_path / "drive.csv"
    file.write_text("t, volts, mode, note\n0,1.5,0x10,a\n0.002,1.5,,b\n0.0035,-0.0005,3,c\n")
    session = costar_session(text=BOARD)
    session.run_until(ms(1))
    end = session.play(file, {"volts": Column("board.adc", 2, scale=1000), "mode": Column("board.adc", 5)},
                       time="t", time_unit=seconds(1))
    assert end == ms(4.5)
    session.run_until(end)
    written = [(r.at, r.register, r.value) for r in session.trace() if r.label == "set"]
    # What didn't change isn't written again, and halves are rounded away from zero.
    assert written == [(ms(1), 2, 1500), (ms(1), 5, 16), (ms(4.5), 2, 0xFFFFFFFF), (ms(4.5), 5, 3)]


def test_errors_in_a_csv_file(costar_session, tmp_path):
    file = tmp_path / "x.csv"
    file.write_text("time,a\n2,1\n1,2\n")
    session = costar_session(text=BOARD)
    with pytest.raises(ValueError, match=r"x.csv has no column b \(it has time, a\)"):
        session.play(file, {"b": Column("board.adc")})
    with pytest.raises(ValueError, match="x.csv:3: times go backwards"):
        session.play(file, {"a": Column("board.adc")})


def test_the_trace_and_the_packets_are_written(costar_session, scenarios, tmp_path):
    session = costar_session(scenarios / "link_nodes.toml")
    session.run_until(ms(30))
    session.write_trace(tmp_path / "trace")
    assert (tmp_path / "trace").read_text() == (scenarios / "link_nodes.trace").read_text()

    session.write_pcap(tmp_path / "wires.pcapng")
    data, blocks = (tmp_path / "wires.pcapng").read_bytes(), []
    while data:
        kind, length = struct.unpack_from("<II", data)
        blocks.append((kind, data[8:length - 4]))
        data = data[length:]
    assert [kind for kind, _ in blocks[:2]] == [0x0A0D0D0A, 1]  # a section, an interface
    packets = [body for kind, body in blocks if kind == 6]
    sent = [r for r in session.trace() if r.label == "tx"]
    assert len(packets) == len(sent) > 0
    interface, high, low, length = struct.unpack_from("<IIII", packets[1])
    assert (interface, high << 32 | low, length) == (0, sent[1].at, len(sent[1].data))
    assert packets[1][20:20 + length] == sent[1].data


def test_records_know_their_device_and_data(costar_session):
    session = costar_session(text=BOARD.replace("}]", '}, { name = "flash", kind = "memory", size = 8 }]'))
    session.set_register("board.adc", 3, 7, at=us(1))
    session.write_memory("board.flash", 2, b"\1\2", at=us(2))
    session.run_until(us(3))
    one, two = session.trace()
    assert (one.device, one.register, one.value, one.data) == ("adc", 3, 7, b"")
    assert (two.device, two.register, two.data) == ("flash", None, b"\1\2")
