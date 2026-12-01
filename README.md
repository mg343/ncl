# NCL Car Testbed

Testbed for comparing path-tracking controllers on the Nonlinear Controls Lab (NCL) autonomous RC car.

## car testbed log

### 11/23

got the repo up + a first figure 8 sim working. no car access yet so sim only for now

setup:
- kinematic bicycle model, 100hz
- pure pursuit for steering (lookahead 0.5m), PI on speed, target 1.5 m/s
- added servo lag (0.1s) + simple force/drag model for speed so its not totally ideal
- figure 8 = lemniscate of gerono, A = 2m, lap is about 12.2m

pure pursuit part is basically just this:
```python
alpha = np.arctan2(py[g] - y, px[g] - x) - th
delta_cmd = np.arctan2(2*L*np.sin(alpha), LOOKAHEAD)
```
where g is the path point 0.5m ahead (by arc length) of the closest point.
had to only search near the last index for the closest point otherwise it
jumps to the other branch at the crossing in the middle

result: around 2.1cm rms cross track error per lap
```
lap  rms [cm]
1    2.063
2    2.133
3    2.13
...
8    2.119
```
basically the same every lap. its cutting the 4 outer corners the same way each time
which is good bc thats exactly what ILC should be able to learn out

tried adding 1kg mid run (lap 5) -- no change at all. speed loop absorbs it and steering
doesnt depend on mass in this model. so for the ILC disturbance test it has to be something
on the steering side (steering gain change or a side push), not mass

<img src="sim/out/baseline_path_1123.png" width="60%">

todo / notes
- wheelbase (0.3) and mass (2.5) are guesses, need to measure on the car
- tue: car account, back up sd card, hardware audit
- by wed: ILC on top of this + lateral disturbance

### 11/24

goals:
- fix perms on car
- get pictures from car cam
- get car moving at all

**perms** -- couldnt get into the old student's stuff at first (permission denied).
beigi copied all of it into my user so thats sorted now. backed up the whole home folder too

**went through the old code** -- big thing: the car is NOT a steered rc car, its a 4 wheel
diff drive (skid steer), no servo. turns by running left/right wheels at diff speeds.
ROS 2 humble + ros2_control, 30 hz loop, wheel PIDs, max ~0.9-1.0 m/s.
also found an old self tuning regulator (RLS w/ forgetting factor) + LSTR.m from the last student,
only ever ran on a sim inverted pendulum though

**car cam** -- OAK-D Lite works, 30 fps. wrote a little script that starts the camera and
streams it to my laptop browser:
```bash
~/mihir_ncl/stream_video/run.sh   # prints a link, ctrl+c to stop
```

<img src="sim/out/car_cam.jpg" width="50%">

**moving** -- got the wheels spinning with the car up on a box. havent driven it on the floor yet

**sim** -- switched from bicycle model to diff drive since theres no steering:
```python
w_cmd = 2*VREF*np.sin(alpha)/LOOKAHEAD   # pure pursuit -> turn rate
vl_cmd = VREF - w_cmd*B/2
vr_cmd = VREF + w_cmd*B/2
```
30 hz (same as the car), 0.7 m/s. baseline now ~1.54 cm rms per lap, still the same every lap

todo
- measure wheel separation (config says 0.24m but a comment says 125mm) + wheel radius + mass
- drive it on the floor

### 12/01

goals:
- get beigi's sim running on my end
- check his sim numbers vs what the car actually has
- lay out the figure 8 zone

**beigi's sim** -- he sent his setup docs (his model + track + test tables, not in the repo).
rebuilt his model in `sim/rover_open_loop.py`, voltage per side in, no controller.
reran his open loop tests (free wheels, straight, spin, circles, lap replay), all within ~1% of his:
```
alpha 0.5    [3.1, 4.0, 4.3, 22.5] 30.0 30.1   out of corridor: none    beigi (3.1, 4.1, 4.3, 22.3, 29.8, 29.6)
```
(replay error in mm at 1/2/4/8 s, end, max offset) -- only matches w/ the rough strip on

<img src="sim/out/replay_a050.png" width="60%">

**car vs sim** -- went through his measurements table, car is ground truth. from the old code/config:
- wheel radius, track, wheelbase match
- car runs at 30 hz not 100 (beigi says prob fine)
- motors wont move under ~38% duty, and duty 0 prob coasts (L298N) instead of braking
- battery prob isnt 12 V (old code read a 4 cell pack), need to check
- gyro range +-250 deg/s would saturate on fast spins

measured by hand:
- overall 0.26 m wide w/ wheels, 0.202 m long, housing 0.155 m wide
- 0.24 m tire center to center (matches config)
- wheel radius ~3.0 cm eyeballed (config says 3.25, roll test to check)

**track** -- laid out the figure 8 zone (2.8 x 1.6 m min), asked jay to move his track over

todo
- weigh it, battery label + voltage, motor + driver model #s
- roll test for wheel radius
- direct duty cmd script so the motor tests can happen
