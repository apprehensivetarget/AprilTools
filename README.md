# AprilTools
A marker-based camera tracker for Blender. Print a tag, film it, and get a moving camera in Blender that matches your footage.

This is a fork of [thegoodhen/AprilTools](https://github.com/thegoodhen/AprilTools), which has a [video introduction](https://www.youtube.com/watch?v=2vklmguETyI). It is based on the [AprilTag library](https://april.eecs.umich.edu/software/apriltag.html) by the University of Michigan.

## Quick start
1. On Windows, download `apriltools-windows.zip` from the [latest release](https://github.com/apprehensivetarget/AprilTools/releases/latest), unpack it and open a command prompt in that folder. If Windows says that `VCRUNTIME140.dll` is missing, install the [Visual C++ Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe). For Macs with Apple silicon, there may be an `apriltools-macos.zip`. It isn't signed, so run `xattr -dr com.apple.quarantine .` in its folder first. On other systems, [build the program](#building).
2. Print a page of `project_apriltag36h11.pdf` (in the download, or in the `bin` folder of the source code). You can cut out the tag along the dotted line.
3. Film your scene with the tag in it.
4. Track the footage. `--path` is a video, or a folder with numbered images (.png, .jpg, .jp2 or .bmp):
   ```
   apriltools --path "C:/myFootage/shot.mp4" --focal-length-mm 35 --sensor-width 36 --tag-size 173
   ```
   The tag size is the side of the black square on your print in millimeters. If you don't know the focal length, [estimate it](#focal-length).
5. In Blender (2.80 or newer), install `apriltags_import.py` (from the same place as the pdf) under Edit > Preferences > Add-ons.
6. In Object Mode, choose File > Import > AprilTools tracking data, and open the track. It is called `track.txt` and is in the folder with your images, or `shot_track.txt` next to a video called `shot.mp4`.

When importing, you can choose whether the camera moves around the tag (the default) or the tag moves in front of the camera. The import replaces the objects called "Camera" and "marker", if there are any. The footage becomes the background of the camera, with image or video frame N on frame N.

Phones often record with a variable frame rate, which makes the footage drift from the track in Blender. Convert such videos to a constant frame rate first.

## Options
| Option | Meaning |
|---|---|
| `--path` | Video, or folder with images |
| `--focal-length-mm`, `--sensor-width` | Focal length and width of the camera sensor in mm |
| `--focal-length-pixels` | Focal length in pixels, instead of the above |
| `--tag-size` | Side of the black square in mm. The default of 173 is only right if the page was printed at 100% |
| `--estimate-focal-length` | [Estimate the focal length](#focal-length) instead of tracking |
| `--quick` | Faster, but less accurate |
| `--multi-tag` | [Use several tags together](#several-tags) |
| `--estimate-lens` | [Estimate the focal length and the lens distortion](#lens-distortion) instead of tracking |
| `--distortion`, `--undistort` | [Correct the lens distortion](#lens-distortion) |
| `--preview` | Write a video (`preview.mp4`) with the tags drawn on the footage: green where they were detected, yellow where they should be but weren't seen |
| `--photogrammetry`, `--max-images` | [Export for making a 3D model](#3d-models-and-gaussian-splats) |
| `--family` | Kind of tag, for example `tagStandard41h12`. The default is `tag36h11`, which is the one in the pdf |
| `--threads` | Number of threads. The default is one per core, but at most 16; each one can need about 230 MB for 4K footage |

### Focal length
The program can estimate the focal length from footage in which the tag is seen at an angle:
```
apriltools --path "C:/myFootage" --estimate-focal-length
```
This doesn't track the footage, but prints the focal length to use with `--focal-length-pixels`. You only have to do this once for each camera, zoom and resolution.

### Several tags
Normally, only one tag is tracked: the one with the lowest id in the first image that has any. Small tags are ignored there if there is a large one. With `--multi-tag`, the camera is tracked as long as any of the tags is visible, and more precisely. The first tag is the origin of the scene. For this to work:
- All tags have to be the same size, and each one needs a different id (use different pages of the pdf).
- They must not move relative to each other. They can be at any angle and distance.
- Each tag has to be seen together with another one in a few images, so that the program can find out where it is.

### Lens distortion
Phones and wide-angle lenses bend straight lines, which Blender's camera can't do. To correct this, first estimate the distortion. Use footage where the tag (or better, several tags with `--multi-tag`) is seen from many angles, fills a large part of the image and gets close to its corners:
```
apriltools --path "C:/myFootage" --estimate-lens
```
This prints the options to use for tracking, for example:
```
apriltools --path "C:/myFootage" --focal-length-pixels 1512.30 --distortion -0.12000,0.03000 --undistort --tag-size 173
```
`--undistort` writes a corrected copy of the footage to a folder called `undistorted`, which is then used in Blender. The values are only valid for the same camera, zoom and resolution.

### 3D models and Gaussian splats
If you film something from all sides, COLMAP or Meshroom can turn the footage into a 3D model. With `--photogrammetry`, AprilTools gives them the camera positions, so it also works for objects where they can't find those themselves, and the model has the right size (one unit is one meter). Put several tags around the object, so that some are always visible, and don't move anything while filming:
```
apriltools --path "C:/myFootage/shot.mp4" --focal-length-pixels 1512.30 --distortion -0.12000,0.03000 --tag-size 100 --multi-tag --photogrammetry
```
This creates the folder `shot_photogrammetry` (or `photogrammetry` in the folder with your images) with up to 200 evenly spread images (change this with `--max-images`). The lens distortion is already removed from them if you use `--distortion`.

**COLMAP:** run this in the folder. The numbers after `camera_params` are the last four in `sparse/0/cameras.txt`:
```
colmap feature_extractor --database_path database.db --image_path images --ImageReader.single_camera 1 --ImageReader.camera_model PINHOLE --ImageReader.camera_params "1512.30,1512.30,960,540"
colmap exhaustive_matcher --database_path database.db
colmap point_triangulator --database_path database.db --image_path images --input_path sparse/0 --output_path sparse/0
```
Now the folder can be used by programs for Gaussian splats that read COLMAP projects. For a dense point cloud (which needs an NVIDIA graphics card), continue with:
```
colmap image_undistorter --image_path images --input_path sparse/0 --output_path dense
colmap patch_match_stereo --workspace_path dense
colmap stereo_fusion --workspace_path dense --output_path dense/fused.ply
```

**Meshroom** (2025.1 or newer): open `meshroom.mg` and press Start. It is Meshroom's normal pipeline, but uses our cameras. The folder can't be moved, because Meshroom needs absolute paths.

## Building
You need CMake 3.16 or newer and OpenCV:
- Ubuntu and Debian: `sudo apt install cmake g++ libopencv-dev`
- Arch Linux: `sudo pacman -Syu cmake opencv`
- macOS with Homebrew: `brew install cmake opencv`

```
git clone --recursive https://github.com/apprehensivetarget/AprilTools
cd AprilTools
cmake -B build
cmake --build build
```
This creates `build/apriltools`. If you cloned without `--recursive`, run `git submodule update --init` first.

To check that everything works:
```
python3 tests/test_tracker.py build --keep footage
blender -b --factory-startup --python-exit-code 1 --python tests/test_import.py -- footage
```

GitHub also builds and tests every change on Linux, macOS and Windows. You can download the results under Actions > Build > Artifacts if you are signed in. The ones for Windows and macOS include OpenCV; on Linux, the version from Ubuntu 24.04 has to be installed. Pushing a tag like `v1.3` publishes them as a release.

## License
GNU GPL 3, see [LICENSE](LICENSE).
