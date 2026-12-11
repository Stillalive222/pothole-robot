# Bitumen Buddy — Arducam ToF volume estimation

A hardware-dependent Python implementation for estimating the volume of an object or depression relative to an empty reference plane using an Arducam ToF depth camera.

**Status:** experimental starting point, not a validated measuring instrument. The camera calls follow the ArducamDepthCamera 0.1.21 Python API. The full pipeline still needs to be run and calibrated on the target Raspberry Pi and camera.

## Hardware and dependencies
- Raspberry Pi and supported Arducam ToF camera (CSI or USB)
- Arducam ToF SDK + Python binding `ArducamDepthCamera`
- Python 3.9+, NumPy, OpenCV, Open3D

Install the vendor SDK using its official instructions:
https://www.arducam.com/docs/tof-camera-getting-started/Install/install.html

Then install Python packages:
```bash
python3 -m pip install -r requirements.txt
```
The Arducam package is intentionally excluded from requirements.txt: the native SDK, drivers and camera configuration must be installed using the vendor instructions.

## Run
From this directory:
```bash
python3 src/tof_volume.py --connection CSI --polarity hole
```
Use `--polarity object` for a raised object, or `both` to integrate either sign of deviation. For USB, pass `--connection USB`.

Optional settings:
```bash
python3 src/tof_volume.py --connection CSI --confidence 30 \
  --plane-threshold-mm 6 --min-height-mm 5 --max-height-mm 250 \
  --polarity hole --roi 20 20 220 160
``
ROI values are pixel coordinates: `X1 Y1 X2 Y2`.

## Capture procedure
1. Fix the camera rigidly and aim at the empty reference surface.
2. Start the script and press Enter to capture the background.
3. Do not move the camera.
4. Place the object / aim at the pothole and press Enter to capture the scene.
5. Inspect the generated mask and height map.
6. Validate against a known-volume object or measured cavity at several positions and distances.

## Method
The script reconstructs XYZ from depth and pinhole intrinsics, fits a plane to the empty-scene point cloud with RANSAC, calculates each scene point's signed distance from that plane, and integrates height over each pixel's projected footprint on the plane. The result is reported in litres.

## Calibration and limitations
- Depth values are assumed to be millimetres (the documented SDK unit); verify using a known-distance target.
- SDK focal-length/principal-point controls are read as pixel intrinsics. If they are unavailable or invalid, supply calibrated values in a JSON file based on `config/intrinsics.example.json`.
- The example intrinsics are placeholders, not usable calibration values.
- The reference surface should be locally planar. A real road rim may require a carefully selected ROI or a locally fitted reference surface.
- ToF multipath, low confidence, sunlight, reflective/dark surfaces and oblique angles can produce bad depth.
- The code does not perform automatic pothole segmentation, IMU compensation, or camera-motion correction.
- Validate accuracy and repeatability before using the estimate to control filler dispensing.

## Outputs
The `outputs/` folder contains background and scene NPZ captures, a scene PLY point cloud, height-deviation and mask images, and `result.json`.

## Official references
- Python API: https://www.arducam.com/docs/tof-camera-getting-started/API/Python_API.html
- Python example: https://www.arducam.com/docs/tof-camera-getting-started/Example/python_example.html
- SDK installation: https://www.arducam.com/docs/tof-camera-getting-started/Install/install.html
