# Benchmarking Device

The following tests are to benchmark OpenCV's PnP algorithm on the Luxonis device.

![alt text](../media/device_frame.png)

## PnP Rotation (Yaw)

I ran this test by taping an image of the unit circle to my table in a room with unique features. I started with the camera's y+ axis flat on the table (upside down) and ran `./slam`. For 10 recorded poses, I kept the camera at 0°, then rotated the camera about its **positive** yaw to the desired degree and held it there for ~20 poses. Then I undid the rotation by brining the camera back to is original position.

For benchmarking the rotation at larger degrees, I had to perform the rotation more slowly due to the processing delay and avoid an invalid match.

<img src="../media/benchmark/rotation_test.png" alt="Rotation test setup" width="500">

### Recorded Data

The poses (quaternion and translation) were recorded, but only the orientation was used.

<table>
  <tr>
    <td><img src="../media/benchmark/pnp_yaw_030.png" alt="30° yaw"></td>
    <td><img src="../media/benchmark/pnp_yaw_045.png" alt="45° yaw"></td>
  </tr>
  <tr>
    <td><img src="../media/benchmark/pnp_yaw_060.png" alt="60° yaw"></td>
    <td><img src="../media/benchmark/pnp_yaw_090.png" alt="90° yaw"></td>
  </tr>
  <tr>
    <td><img src="../media/benchmark/pnp_yaw_120.png" alt="120° yaw"></td>
    <td><img src="../media/benchmark/pnp_yaw_135.png" alt="135° yaw"></td>
  </tr>
  <tr>
    <td><img src="../media/benchmark/pnp_yaw_150.png" alt="150° yaw"></td>
    <td><img src="../media/benchmark/pnp_yaw_180.png" alt="180° yaw"></td>
  </tr>
</table>


### Qualitative Results

For each run, I calculated the `mean/median` drift degree

| Turn | # of Poses | Start (expect 0°) | At target | Back at 0° |
|---:|---:|---:|---:|---:|
| 30° | 40 | +0.10 / +0.01 | +1.27 / +1.27 | +1.68 / +1.68 |
| 45° | 40 | +0.28 / +0.04 | −1.30 / −1.47 | +2.79 / +2.99 |
| 60° | 44 | −0.17 / −0.03 | −3.40 / −3.65 | +5.12 / +4.97 |
| 90° | 50 | −0.02 / −0.10 | −2.37 / −2.05 | +2.11 / +2.48 |
| 120° | 60 | +0.29 / +0.12 | +1.30 / +1.33 | −0.66 / −0.43 |
| 135° | 66 | −0.17 / −0.00 | +3.69 / +3.76 | +4.92 / +4.92 |
| 150° | 80 | −0.14 / +0.00 | −5.05 / −5.04 | +1.46 / +1.27 |
| 180° | 110 | −0.34 / −0.38 | −6.02 / −5.83 | −7.39 / −8.04 |

<br>

<img src="../media/benchmark/pnp_yaw_heatmap.png" alt="PnP yaw drift heatmap" width="500">



### Analysis
- The drift is low on a stationary camera, and PnP is able to capture that
- The drift can quickly compoud as seen with the high error rate when returning back to 0°


### Additional Tests

Given more time, I would like to perform the following test:
- rotation around roll, pitch
- rotation in a feature-less environment to test worst case scenario


## PnP Translation (x, y, z)

I ran this test by setting the parameter `RECORD_GROUND_TRUTH = true`, and setting each ground truth step to `50mm`. While running `./slam` I slowly move the camera along one axis next to a ruler (presence of human error), and pressed `ENTER` every ground truth step.

To plot the data, run: `python3 utils/benchmark_helper/plot_translation_error.py data/poses/MMDD_HHMMSS.csv x`


<img src="../media/benchmark/translation_test.png" alt="Tranlation test setup" width="500">


### Recorded Data

<img src="../media/benchmark/pnp_translation_x.png" alt="PnP translation along x">
<img src="../media/benchmark/pnp_translation_y.png" alt="PnP translation along y">
<img src="../media/benchmark/pnp_translation_z.png" alt="PnP translation along z">

### Qualitative Results

**x, run `1215_122120`**

| Step | Poses | Expected x | Drift (mean / median) | y (ref = 0) | z (ref = 0) |
|---:|---:|---:|---:|---:|---:|
| 1 | 10–11 | 50 | −28.3 / −28.3 | −37.4 | −3.5 |
| 2 | 16–17 | 100 | −63.0 / −63.0 | −44.0 | −16.9 |
| 3 | 20–21 | 150 | −104.0 / −104.0 | −51.7 | −29.2 |
| 4 | 26–27 | 200 | −143.5 / −143.5 | −63.6 | −54.3 |

**y, run `1215_122357`** (moved along −y; flipped so the steps read positive)

| Step | Poses | Expected y | Drift (mean / median) | x (ref = 0) | z (ref = 0) |
|---:|---:|---:|---:|---:|---:|
| 1 | 6–7 | 50 | −28.0 / −28.0 | −14.4 | −6.4 |
| 2 | 10–11 | 100 | +49.2 / +49.2 | −49.4 | −44.6 |
| 3 | 12–13 | 150 | +20.4 / +20.4 | +44.0 | −64.4 |
| 4 | 16–17 | 200 | −18.3 / −18.3 | +239.3 | −112.7 |

**z, run `1215_041103`**

| Step | Poses | Expected z | Drift (mean / median) | x (ref = 0) | y (ref = 0) |
|---:|---:|---:|---:|---:|---:|
| 1 | 4–5 | 50 | +3.1 / +3.1 | +21.2 | −15.2 |
| 2 | 12–13 | 100 | +1.4 / +1.4 | +24.8 | −32.6 |
| 3 | 20–21 | 150 | +6.9 / +6.9 | +47.1 | −30.8 |
| 4 | 28–29 | 200 | +11.1 / +11.1 | +64.9 | −22.3 |

### Analysis
- The translation is accurate along the z axis, but not at all with the x and y axis
- When isolating an axis for rotation, drift still compounds on the other two axis


### Additional Tests

Given more time, I would like to perform the following test:
- more refined steps along each axis
- have a proper test setup to ensure linear transformation

<br>


## IMU (Rotation ONLY)

Readings from this [commit](https://github.com/VivianMak/visual-inertial-slam/commit/6f940a27bfc122b2555476bc798a7add6034d011)

First lay the camera on a flat surface and record the imu reading for the following orientations.

```
flat on table:
  [  1.0000  -0.0001  -0.0004   0.0000]
  [  0.0002   1.0000  -0.0020   0.0000]
  [  0.0004   0.0020   1.0000   0.0000]
  [  0.0000   0.0000   0.0000   1.0000]

turning to one side:
  [ -0.0903  -0.9866   0.1362   0.0000]
  [  0.9936  -0.0987  -0.0565   0.0000]
  [  0.0691   0.1302   0.9891   0.0000]
  [  0.0000   0.0000   0.0000   1.0000]

turning the other side:
  [ -0.0980   0.9952   0.0022   0.0000]
  [ -0.9951  -0.0981   0.0115   0.0000]
  [  0.0117  -0.0010   1.0000   0.0000]
  [  0.0000   0.0000   0.0000   1.0000]

upside down:
  [ -0.9104  -0.0027   0.4138   0.0000]
  [ -0.0049  -0.9999  -0.0176   0.0000]
  [  0.4139  -0.0180   0.9102   0.0000]
  [  0.0000   0.0000   0.0000   1.0000]

```


### Resources

- https://en.wikipedia.org/wiki/Rodrigues%27_rotation_formula
- see vivians notebook