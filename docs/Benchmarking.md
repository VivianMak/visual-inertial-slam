# Benchmarking Device

TODO
- testing the drift from rotation
  - rotate around each axis (x,y,z)
  - record in a controlled room with good lighting and distrinct features -- esentailly do best case scenario
  - also do worst case scenario
- testing the drift from translation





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