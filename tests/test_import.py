"""Usage: blender -b --factory-startup --python-exit-code 1 --python tests/test_import.py [-- FOOTAGE]

FOOTAGE is a folder kept by test_tracker.py --keep."""
import os
import sys
import tempfile

import bpy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(ROOT, "bin"))
import apriltags_import

apriltags_import.register()
scene = bpy.context.scene

# The default scene already has a camera, which gets replaced.
bpy.ops.import_test.some_data(filepath=os.path.join(ROOT, "testAnim", "track.txt"))
cam = bpy.data.objects["Camera"]
assert scene.camera == cam
assert (scene.frame_start, scene.frame_end) == (1, 81)
assert abs(cam.data.lens - 35) < 0.001
background = cam.data.background_images[0]
for frame in (1, 40, 81):
    scene.frame_set(frame)
    image = background.image.filepath_from_user(image_user=background.image_user)
    assert os.path.basename(image) == "%04d.png" % frame, (frame, image)
# The first image looks straight at the tag from 1.39 m.
scene.frame_set(1)
assert abs(cam.matrix_world.translation.z - 1.39) < 0.01, cam.matrix_world

with tempfile.TemporaryDirectory() as tmp:
    # A tag turning past 180 degrees doesn't spin back between two frames. The footage is missing, which is only a warning.
    path = os.path.join(tmp, "track.txt")
    with open(path, "w") as f:
        f.write("missing.png\n35,36,173,0,0,0,0\n1,3.1,0,0,0,0,1\n2,-3.1,0,0,0,0,1\n")
    bpy.ops.import_test.some_data(filepath=path, type='MOVING_TAG')
    marker = bpy.data.objects["marker"]
    scene.frame_set(1)
    angle = marker.rotation_euler.z
    scene.frame_set(2)
    assert abs(marker.rotation_euler.z - angle) < 0.1, (angle, marker.rotation_euler.z)

    # A bad file is refused without touching the scene.
    with open(path, "w") as f:
        f.write("nonsense\n")
    objects = set(bpy.data.objects)
    try:
        bpy.ops.import_test.some_data(filepath=path)
        assert False, "a bad file was accepted"
    except RuntimeError:
        pass
    assert set(bpy.data.objects) == objects

# A video and undistorted images are found next to the track, even though it was made with a relative path.
if "--" in sys.argv:
    footage = os.path.abspath(sys.argv[sys.argv.index("--") + 1])
    for track, source, name in (("video_track.txt", 'MOVIE', "video.mp4"),
                                ("track.txt", 'SEQUENCE', os.path.join("undistorted", "0001.png"))):
        bpy.ops.import_test.some_data(filepath=os.path.join(footage, track))
        background = bpy.data.objects["Camera"].data.background_images[0]
        assert background.image.source == source
        assert background.image.filepath == os.path.join(footage, name), background.image.filepath
        assert background.image_user.frame_duration == 60

print("OK")
