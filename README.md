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
Convert this footage to a sequence of .png or .jpg files (you can use Blender for this)

  Install the .py plugin located in ./bin/ into your Blender 2.80 or newer (Inside Blender: Edit/Preferences/Addons/Install...) then go in the bin folder, right click on the folder (not on any file, just on empty space), select "Run command prompt here". Inside the command prompt, you can run (by typing it in and then pressing enter):
  
```
apriltools.exe --path "PATH_TO_THE_FOLDER_WITH_THE_IMAGE_SEQUENCE_INSIDE" --focal-length-mm FOCAL_LENGTH_IN_MILLIMETERS --sensor-width SENSOR_WIDTH_IN_MILLIMETERS
```

That is, for example
```
apriltools.exe --path "C:/myFootage/" --focal-length-mm 35.00 --sensor-width 36.00
```
Add `--tag-size SIZE_IN_MILLIMETERS` to get the scale of the scene right. Measure the side of the black square on your print; without this option, 173 mm is assumed, which is only true if you printed the page at 100%.

If several tags are visible, the one with the lowest id in the first frame that has a tag is tracked.

Note: the prebuilt `apriltools.exe` is older than the source code. It tracks the lowest visible id in each image separately, and takes the frame number from the first number in the file name instead of the last one. Build from source to get the current version.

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
python3 tests/test_tracker.py build/apriltools
blender -b --factory-startup --python-exit-code 1 --python tests/test_import.py
```

## Donations

This software is and always will be free, but if you support the development, it will be largely appreciated:

[![Donate](https://img.shields.io/badge/Donate-PayPal-green.svg)](https://www.paypal.com/cgi-bin/webscr?cmd=_s-xclick&hosted_button_id=QHXE57NKFC3QL)

ETH: 0x2E4d8B0319D3e1E6428aC9B7dDf862D376A99e21

BTC: 1DTzg2yxkgudJNwYmGrbg6T9DPLNbDMkbq
