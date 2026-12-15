# Benchmarking Device



## PnP Rotation (Yaw)

I ran this test by taping an image of the unit circle to my table in a room with unique features. I started with the camera's y+ axis flat on the table (upside down) and ran `./slam`. For 10 recorded poses, I kept the camera at 0°, then rotated the camera about its **positive** yaw to the desired degree and held it there for ~20 poses. Then I undid the rotation by brining the camera back to is original position.

For benchmarking the rotation at larger degrees, I had to perform the rotation more slowly due to the processing delay and avoid an invalid match.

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

Explanation of test

### Recorded Data

### Qualitative Results

---
## IMU (Rotation ONLY)

Readings from this [commit](https://github.com/VivianMak/visual-inertial-slam/commit/6f940a27bfc122b2555476bc798a7add6034d011)

First lay the camera on a flat surface and record the imu reading for the following orientations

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


## Resources

- https://en.wikipedia.org/wiki/Rodrigues%27_rotation_formula
- see vivians notebook