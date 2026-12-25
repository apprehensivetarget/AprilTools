import os
import re

import bpy
from bpy.props import EnumProperty, StringProperty
from bpy.types import Operator
from bpy_extras.io_utils import ImportHelper
from mathutils import Matrix

bl_info = {
    "name": "Import AprilTools tracking data",
    "location": "File > Import",
    "category": "Import-Export",
    "version": (1, 2, 0),
    "blender": (2, 80, 0),
}


def read_track(filepath):
    """Return the path to the first image, (focal length, sensor width, tag size) in mm, and the tracked frames."""
    with open(filepath, encoding="utf-8", errors="replace") as f:
        first_image = f.readline().strip()
        rows = [[float(value) for value in line.split(",")] for line in f if line.strip()]
    if len(rows) < 2 or any(len(row) != 7 for row in rows):
        raise ValueError("expected the camera settings and at least one tracked frame")

    # The recorded path is wrong if it was relative or the footage was moved. The track is saved next to the footage,
    # or next to the folder with the undistorted footage.
    if not os.path.isabs(first_image) or not os.path.exists(first_image):
        parts = re.split(r"[\\/]", first_image)
        candidates = [os.path.join(os.path.dirname(filepath), *parts[-count:]) for count in (2, 1)]
        first_image = next(filter(os.path.exists, candidates), candidates[-1])
    return first_image, rows[0][:3], rows[1:]


def tag_matrix(row):
    """Convert a tracked frame to the pose of the tag relative to the camera, in Blender's coordinates."""
    rz, ry, rx, x, y, z = row[1:]
    # AprilTags' camera looks along +Z with Y down, Blender's looks along -Z with Y up.
    return (Matrix.Translation((x, -y, -z))
            @ Matrix.Rotation(-rz, 4, 'Z')
            @ Matrix.Rotation(-ry, 4, 'Y')
            @ Matrix.Rotation(rx, 4, 'X'))


def replace_object(name, add_operator, **kwargs):
    old = bpy.data.objects.get(name)
    if old is not None:
        bpy.data.objects.remove(old)
    add_operator(enter_editmode=False, location=(0, 0, 0), rotation=(0, 0, 0), **kwargs)
    obj = bpy.context.active_object
    obj.name = name
    return obj


def import_track(operator, context, filepath, target):
    # Read everything first, so that a bad file doesn't cost the user their camera.
    try:
        first_image, (focal_length, sensor_width, tag_size), track = read_track(filepath)
    except (OSError, ValueError) as e:
        operator.report({'ERROR'}, "Not a valid AprilTools track: %s" % e)
        return {'CANCELLED'}

    first_frame = int(track[0][0])
    last_frame = int(track[-1][0])
    scene = context.scene
    scene.unit_settings.system = 'METRIC'
    scene.frame_start = first_frame
    scene.frame_end = last_frame

    marker = replace_object("marker", bpy.ops.mesh.primitive_plane_add, size=1)
    marker.scale = (tag_size / 1000, tag_size / 1000, 1)
    cam = replace_object("Camera", bpy.ops.object.camera_add)
    cam.data.lens = focal_length
    cam.data.sensor_width = sensor_width
    if scene.camera is None:
        scene.camera = cam

    obj = cam if target == 'MOVING_CAM' else marker
    for row in track:
        pose = tag_matrix(row)
        if target == 'MOVING_CAM':
            pose.invert()
        # Staying close to the previous angles avoids 360 degree spins between two frames.
        obj.rotation_euler = pose.to_euler('XYZ', obj.rotation_euler)
        obj.location = pose.translation
        obj.keyframe_insert(data_path='rotation_euler', frame=row[0])
        obj.keyframe_insert(data_path='location', frame=row[0])

    try:
        image = bpy.data.images.load(first_image)
    except RuntimeError as e:
        operator.report({'WARNING'}, "The track was imported, but the footage couldn't be loaded: %s" % e)
        return {'FINISHED'}
    if image.source != 'MOVIE':
        image.source = 'SEQUENCE'
    cam.data.show_background_images = True
    background = cam.data.background_images.new()
    background.image = image
    # Show image number N on frame N, where its keyframe is.
    background.image_user.frame_start = 1
    background.image_user.frame_duration = last_frame
    return {'FINISHED'}


class ImportMovement(Operator, ImportHelper):
    """Import the movement tracked by AprilTools, replacing the objects named Camera and marker"""
    bl_idname = "import_test.some_data"
    bl_label = "Import AprilTools camera tracking data"
    bl_options = {'UNDO'}

    # ImportHelper mixin class uses this
    filename_ext = ".txt"

    filter_glob: StringProperty(
        default="*.txt",
        options={'HIDDEN'},
        maxlen=255,  # Max internal buffer length, longer would be clamped.
    )

    type: EnumProperty(
        name="Movement target",
        description="Whether the camera should be static and the tag moving, or vice versa.",
        items=(
            ('MOVING_CAM', "Moving camera", "Tag is static, camera is moving around it."),
            ('MOVING_TAG', "Moving tag", "Camera is static, tag is moving."),
        ),
        default='MOVING_CAM',
    )

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def execute(self, context):
        return import_track(self, context, self.filepath, self.type)


def menu_func_import(self, context):
    self.layout.operator(ImportMovement.bl_idname, text="AprilTools tracking data")


def register():
    bpy.utils.register_class(ImportMovement)
    bpy.types.TOPBAR_MT_file_import.append(menu_func_import)


def unregister():
    bpy.types.TOPBAR_MT_file_import.remove(menu_func_import)
    bpy.utils.unregister_class(ImportMovement)


if __name__ == "__main__":
    register()
