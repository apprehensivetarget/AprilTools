# AprilTools
A marker-based camera tracker for Blender based around the AprilTags Library by University of Michigan
https://april.eecs.umich.edu/software/apriltag.html

## Staying in the loop
Subscribe to this youtube channel to get updates when a new version of AprilTools is released!
https://www.youtube.com/watch?v=2vklmguETyI&feature=youtu.be

## Usage
Download everything (Clone or download -> Download ZIP); unpack.
Print out one of the pages of the pdf files in the ./bin/ directory;
Shoot the footage with this printed out page in frame (you can cut out just the tag along the dotted line)
Use the video as it is, or convert it to a sequence of .png or .jpg files (you can use Blender for this)

  Install the .py plugin located in ./bin/ into your Blender 2.80 or newer (Inside Blender: Edit/Preferences/Addons/Install...) then go in the bin folder, right click on the folder (not on any file, just on empty space), select "Run command prompt here". Inside the command prompt, you can run (by typing it in and then pressing enter):
  
```
apriltools.exe --path "PATH_TO_THE_FOLDER_WITH_THE_IMAGE_SEQUENCE_INSIDE" --focal-length-mm FOCAL_LENGTH_IN_MILLIMETERS --sensor-width SENSOR_WIDTH_IN_MILLIMETERS
```

That is, for example
```
apriltools.exe --path "C:/myFootage/" --focal-length-mm 35.00 --sensor-width 36.00
```
Add `--tag-size SIZE_IN_MILLIMETERS` to get the scale of the scene right. Measure the side of the black square on your print; without this option, 173 mm is assumed, which is only true if you printed the page at 100%.

**The options from here up to "Focal length" don't exist in the prebuilt `apriltools.exe` in `./bin/`, which is older than the source code.** [Build from source](#building) or use an automatic build to get them.

`--path` can also be a video, for example `--path "C:/myFootage/shot.mp4"`. The track is then saved next to it as `shot_track.txt`. Phones often record with a variable frame rate, which makes the footage drift from the track in Blender; convert such videos to a constant frame rate first.

### Several tags
Without further options, the tag with the lowest id in the first image that has a tag is tracked, and the others are ignored. With `--multi-tag`, all tags are used together: the camera is tracked as long as any of them is visible, and more precisely. For this to work:
- All tags have to be the same size, and each one needs a different id (use different pages of the pdf).
- They must not move relative to each other. They can be at any angle and distance.
- Each tag has to be seen together with another one in a few images, so that the program can find out where it is.

The first tag is the origin of the scene.

### Lens distortion
Wide-angle lenses and phones bend straight lines, which Blender's camera can't do. To correct it, first estimate the distortion of your lens. Use footage where the tag (or better, several tags with `--multi-tag`) is seen from many angles, fills a large part of the image and gets close to its corners:
```
apriltools --path "PATH_TO_FOOTAGE" --estimate-lens
```
This prints the options to use for tracking, like this:
```
apriltools --path "PATH_TO_FOOTAGE" --focal-length-pixels 1512.30 --distortion -0.12000,0.03000 --undistort --tag-size 173
```
`--undistort` writes a corrected copy of the footage to a folder called `undistorted`, which is then used in Blender. The result is only valid for the same camera, zoom and resolution.

### Other options
- `--preview` writes a video (`preview.mp4`) with the tracked tags drawn on the footage. Tags are green where they were detected, and yellow where they should be but weren't seen.
- `--family` selects a different kind of tag, for example `--family tagStandard41h12`. Run with `--help` for all options, and with a wrong name for a list of families.
- `--threads` sets the number of threads. The default is one per core, but at most 8; each one needs about 230 MB for 4K footage.

### Focal length
If you don't know the focal length of your camera in mm and the sensor width, you can instead provide the focal length in pixels by running
```
apriltools.exe --path "PATH_TO_THE_FOLDER_WITH_THE_IMAGE_SEQUENCE_INSIDE" --focal-length-pixels FOCAL_LENGTH_IN_PIXELS
```
That is, for example
```
apriltools.exe --path "C:/myFootage/" --focal-length-pixels 2000
```
This application can determine the focal length in pixels automatically from the footage. You only have to do this once and then you can reuse the result. To estimate the focal length, run:

```
apriltools.exe --path "PATH_TO_THE_FOLDER_WITH_THE_IMAGE_SEQUENCE_INSIDE" --estimate-focal-length
```
That is, for example
```
apriltools.exe --path "C:/myFootage/"  --estimate-focal-length
```
This will NOT track the footage, but instead it will calculate the focal length in pixels, allowing you to use this info to track your footage.

Having installed the plugin into Blender, you can go to File->Import->AprilTools tracking data (inside Blender, in Object Mode). This replaces the objects called "Camera" and "marker", if there are any.
You then need to choose whether you want the tracking data to be interpreted as a tag being static and the camera orbiting around it (default), or whether you want the camera to be static and the tag to move.

The tracking data will be located in the folder your footage is in. 
The importer will generate a keyframe for the camera or the tag for each tracked image, and show the footage as the background of the camera. The image with number N in its name ends up on frame N.

## Automatic builds
GitHub builds and tests every change on Linux, macOS and Windows. The results are under Actions -> Build -> Artifacts. The Windows one is self-contained; the others need OpenCV to be installed (on Linux, the version from Ubuntu 24.04). Pushing a tag like `v1.2` publishes them as a release.

## Building
Make sure you have cmake (3.16 or newer) and opencv installed.

For MacOS, with homebrew:
```
brew install cmake opencv
```

For Ubuntu:
```
apt install cmake libopencv-dev
```

For Arch Linux:
```
sudo pacman -Syu cmake opencv
```

Make sure that you clone recursively:
```
git clone --recursive https://github.com/thegoodhen/AprilTools
cd AprilTools
``` 

Now to compile, from the source directory run the following:
```
cmake -B build
cmake --build build
```
This creates `build/apriltools`, which takes the same options as `apriltools.exe` above. If you cloned without `--recursive`, run `git submodule update --init` first.

To check that everything works:
```
python3 tests/test_tracker.py build --keep footage
blender -b --factory-startup --python-exit-code 1 --python tests/test_import.py -- footage
```

## Donations

This software is and always will be free, but if you support the development, it will be largely appreciated:

[![Donate](https://img.shields.io/badge/Donate-PayPal-green.svg)](https://www.paypal.com/cgi-bin/webscr?cmd=_s-xclick&hosted_button_id=QHXE57NKFC3QL)

ETH: 0x2E4d8B0319D3e1E6428aC9B7dDf862D376A99e21

BTC: 1DTzg2yxkgudJNwYmGrbg6T9DPLNbDMkbq
