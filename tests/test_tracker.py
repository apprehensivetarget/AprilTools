"""Usage: python3 tests/test_tracker.py build/apriltools"""
import pathlib
import shutil
import subprocess
import sys
import tempfile

BINARY = pathlib.Path(sys.argv[1]).resolve()
FOOTAGE = pathlib.Path(__file__).resolve().parent.parent / "testAnim"
LENS = ["--focal-length-mm", "35", "--sensor-width", "36", "--tag-size", "173"]


def run(folder, *args):
    return subprocess.run([BINARY, "--path", folder, *args], capture_output=True, text=True)


def read(track):
    return [[float(value) for value in line.split(",")] for line in track.read_text().splitlines()[1:]]


with tempfile.TemporaryDirectory() as tmp:
    tmp = pathlib.Path(tmp)

    # The sample footage gives the known track.
    full = tmp / "full"
    shutil.copytree(FOOTAGE, full, ignore=shutil.ignore_patterns("track.txt"))
    result = run(full, *LENS)
    assert result.returncode == 0, result.stderr
    track, expected = read(full / "track.txt"), read(FOOTAGE / "track.txt")
    assert len(track) == len(expected) == 82
    for row, expected_row in zip(track, expected):
        assert all(abs(a - b) < 0.002 for a, b in zip(row, expected_row)), (row, expected_row)

    # It was rendered with a 35 mm lens on a 36 mm sensor, 640 px wide: 622 px.
    result = run(full, "--estimate-focal-length")
    assert abs(float(result.stdout.split("Best guess: ")[1].split()[0]) - 622.2) < 5, result.stdout

    # The frame number is the last number in the name, and frames are sorted by it.
    named = tmp / "named"
    named.mkdir()
    for number in (10, 9, 1):
        shutil.copy(FOOTAGE / ("%04d.png" % number), named / ("shot2_%d.PNG" % number))
    assert run(named, *LENS).returncode == 0
    assert [row[0] for row in read(named / "track.txt")[1:]] == [1, 9, 10]

    # A failed run reports it and keeps the previous track.
    broken = tmp / "broken"
    broken.mkdir()
    (broken / "0001.png").write_text("not an image")
    (broken / "track.txt").write_text("previous")
    assert run(broken, *LENS).returncode == 1
    assert (broken / "track.txt").read_text() == "previous"

print("OK")
