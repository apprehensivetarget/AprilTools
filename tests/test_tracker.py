"""Usage: python3 tests/test_tracker.py BUILD_FOLDER [--keep FOLDER]

With --keep, the footage with lens distortion and its tracks are written to FOLDER, for tests/test_import.py.
"""
import argparse
import json
import math
import pathlib
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("build", type=pathlib.Path)
parser.add_argument("--keep", type=pathlib.Path)
args = parser.parse_args()


def find(program):
    # Visual Studio puts them into build/Release
    return next(path for path in args.build.resolve().rglob(program + "*") if path.name in (program, program + ".exe"))


APRILTOOLS, MAKE_FOOTAGE = find("apriltools"), find("make_footage")
SAMPLE = pathlib.Path(__file__).resolve().parent.parent / "testAnim"
SAMPLE_LENS = ["--focal-length-mm", "35", "--sensor-width", "36", "--tag-size", "173"]
LENS = ["--focal-length-pixels", "600", "--tag-size", "100"]


def run(path, *options, cwd=None):
    return subprocess.run([APRILTOOLS, "--path", path, *options], capture_output=True, text=True, cwd=cwd)


def track(path, *options, cwd=None):
    result = run(path, *options, cwd=cwd)
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


def read(path):
    return [[float(value) for value in line.split(",")] for line in path.read_text().splitlines()[1:]]


def matrix(z, y, x):
    cz, sz, cy, sy, cx, sx = math.cos(z), math.sin(z), math.cos(y), math.sin(y), math.cos(x), math.sin(x)
    return [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
            sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
            -sy, cy * sx, cy * cx]


def check(path, truth, frames, degrees, millimeters):
    """Check the number of tracked frames and that all of them are close to the truth."""
    rows = read(path)[1:]
    truth = {row[0]: row for row in read(truth)[1:]}
    assert len(rows) == frames, len(rows)
    for row in rows:
        expected = truth[row[0]]
        trace = sum(a * b for a, b in zip(matrix(*row[1:4]), matrix(*expected[1:4])))
        angle = math.degrees(math.acos(max(-1, min(1, (trace - 1) / 2))))
        distance = 1000 * math.dist(row[4:], expected[4:])
        assert angle < degrees and distance < millimeters, (row[0], angle, distance)


with tempfile.TemporaryDirectory() as tmp:
    tmp = pathlib.Path(tmp)

    def make(scene, *family):
        folder = tmp / (scene + "".join(family))
        folder.mkdir()
        subprocess.run([MAKE_FOOTAGE, scene, folder, *family], check=True)
        return folder

    # The sample footage gives the known track.
    sample = tmp / "sample"
    shutil.copytree(SAMPLE, sample, ignore=shutil.ignore_patterns("track.txt"))
    track(sample, *SAMPLE_LENS)
    rows, expected = read(sample / "track.txt"), read(SAMPLE / "track.txt")
    assert len(rows) == len(expected) == 82
    for row, expected_row in zip(rows, expected):
        assert all(abs(a - b) < 0.002 for a, b in zip(row, expected_row)), (row, expected_row)

    # It was rendered with a 35 mm lens on a 36 mm sensor, 640 px wide: 622 px.
    guess = track(sample, "--estimate-focal-length").split("Best guess: ")[1].split()[0]
    assert abs(float(guess) - 622.2) < 5, guess

    # The frame number is the last number in the name, and frames are sorted by it.
    named = tmp / "named"
    named.mkdir()
    for number in (10, 9, 1):
        shutil.copy(SAMPLE / ("%04d.png" % number), named / ("shot2_%d.PNG" % number))
    track(named, *SAMPLE_LENS)
    assert [row[0] for row in read(named / "track.txt")[1:]] == [1, 9, 10]

    # A failed run reports it and keeps the previous track.
    broken = tmp / "broken"
    broken.mkdir()
    (broken / "0001.png").write_text("not an image")
    (broken / "track.txt").write_text("previous")
    assert run(broken, *LENS).returncode == 1
    assert (broken / "track.txt").read_text() == "previous"
    for bad in (["--family", "nonsense"], ["--threads", "0"], ["--distortion", "1"], ["--undistort"]):
        assert run(sample, *SAMPLE_LENS, *bad).returncode == 1, bad

    # A tiny tag doesn't flip.
    far = make("far")
    assert "Prevented the tag from flipping" in track(far, *LENS)
    check(far / "track.txt", far / "truth.txt", 60, 8, 100)

    # The number of threads doesn't change the result.
    before = (far / "track.txt").read_text()
    track(far, *LENS, "--threads", "1")
    assert (far / "track.txt").read_text() == before

    # A different family is only found if asked for.
    family = make("one", "tag16h5")
    assert run(family, *LENS).returncode == 1
    track(family, *LENS, "--family", "tag16h5")
    check(family / "track.txt", family / "truth.txt", 60, 1, 1)

    # With several tags, the camera is tracked after the first one has left the image. A moving tag is ignored.
    moving = make("moving")
    track(moving, *LENS)
    check(moving / "track.txt", moving / "truth.txt", 31, 1, 1)
    output = track(moving, *LENS, "--multi-tag")
    assert "ignoring tag 3" in output and "Tracked 4 tags" in output, output
    check(moving / "track.txt", moving / "truth.txt", 60, 1, 2)

    # The lens distortion is estimated from the footage and removed from it. This also covers videos.
    lens = make("lens")
    output = track(lens, "--estimate-lens", "--multi-tag")
    distortion = output.split("--distortion ")[1].split()[0]
    focal_length = output.split("--focal-length-pixels ")[1].split()[0]
    assert abs(float(focal_length) - 600) < 1.5 and abs(float(distortion.split(",")[0]) + 0.2) < 0.005, output
    for path, result, *undistort in ("video.mp4", "video_track.txt"), (".", "track.txt", "--undistort"):
        track(path, "--focal-length-pixels", focal_length, "--tag-size", "100", "--distortion", distortion,
              "--multi-tag", "--preview", *undistort, cwd=lens)
        check(lens / result, lens / "truth.txt", 60, 1, 2)
    assert (lens / "preview.mp4").stat().st_size > 10000 and (lens / "video_preview.mp4").stat().st_size > 10000
    assert len(list((lens / "undistorted").iterdir())) == 60

    # The photogrammetry export has the same cameras as the track, in both formats.
    output = track("video.mp4", *LENS, "--distortion=-0.2,0.05", "--multi-tag", "--photogrammetry", "--max-images", "10",
                   cwd=lens)
    export = lens / "video_photogrammetry"
    assert "Exported 10 images" in output and len(list((export / "images").iterdir())) == 10
    json.loads((export / "meshroom.mg").read_text())
    scene = json.loads((export / "cameras.sfm").read_text())
    colmap = (export / "sparse" / "0" / "images.txt").read_text().splitlines()[::2]
    rows = read(lens / "video_track.txt")[1:]
    assert len(colmap) == len(scene["views"]) == len(scene["poses"]) == 10
    for i, (line, view, pose) in enumerate(zip(colmap, scene["views"], scene["poses"])):
        row = rows[i * 59 // 9]
        rotation = matrix(*row[1:4])
        w, x, y, z, *translation = map(float, line.split()[1:8])
        assert math.dist(translation, row[4:]) < 1e-5
        from_quaternion = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                           2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                           2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]
        assert math.dist(from_quaternion, rotation) < 1e-5
        transform = pose["pose"]["transform"]
        assert math.dist(transform["rotation"], [rotation[3 * r + c] for c in range(3) for r in range(3)]) < 1e-5
        center = [-sum(rotation[3 * r + c] * row[4 + r] for r in range(3)) for c in range(3)]
        assert math.dist(transform["center"], center) < 1e-5
        assert pathlib.Path(view["path"]).samefile(export / "images" / line.split()[9])
    assert run("video.mp4", *LENS, "--photogrammetry", cwd=lens).returncode == 1  # don't mix it with old images

    if args.keep:
        shutil.copytree(lens, args.keep, dirs_exist_ok=True)

print("OK")
