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

### 12/05

goals:
- car code for moving + following the tape (`car/mihir_ncl/movement/`)
- tape out the middle of the figure 8 + test the scripts on the car
- poster figures

**movement scripts** -- in order: drive forward, teleop from the laptop, camera stream w/ the tape detection drawn on, drive + stream, then follow the tape (pure pursuit on the tape it sees, remembers tape thats gone under the car w/ odom). all on top of the old ros stack (same cmd_vel topic as the old teleop, its 0.5 s timeout = watchdog). speeds kept over ~0.4 m/s per wheel bc the motor code bumps anything under 38% duty up to 38%. follow logs every frame + `plot_run.py` splits it into laps

**track** -- taped the middle X of the 8 as two straight 49.5 in lines (35.5 deg off the long axis), longest straight pieces that stay within 1/2 in of the real curve. curves later as more straight pieces

**on the car**
- pi didnt power up at first -- battery box light on, pi dead. after messing w/ the battery side it came back. something off w/ how the battery powers the pi vs everything else, need to look into it
- camera + tape stream work on the car (~20 fps, 36 ms per frame on the pi)
- motors blocked: they need the pigpio daemon started w/ sudo after every boot, my user doesnt have sudo or gpio access. asked beigi for access

**poster figures** -- `graphics/`, one script per figure, `./graphics/make_all.sh`. new lap sim (`graphics/lap_sim.py`, illustrative, car model not matched yet): pure pursuit alone = 15.1 mm rms every lap, same every lap. + ilc on the turn rate per cm of track: 15.2 -> 3.5 mm by ~lap 15. new disturbance at lap 21 (one side 10% weaker): feedback goes to 30 mm and stays, ilc spikes to 24 mm and relearns to 3.6 mm in ~5 laps

todo
- motor tests once i have access (forward, teleop, drive stream, follow tape), then pipeline frames + video for the poster
- measurements: weigh it, battery, roll test, wheelbase
- battery power issue

### 12/07

goals:
- finish the measurements that dont need the motors
- get motor access + check the whole drive chain on the car
- motor measurements w/ the car up on a box

**measurements** -- mass 2.210 kg ready to run, wheel radius 32.5 mm, center of mass at the center of the wheels. battery is a waveshare UPS HAT (E) (from the old battery code), 4S li-ion, 16.8 V full. 2 of the same pack, one for the pi, one for the motors

**battery** -- the pi's pack wont power the pi anymore, prob drained (left on, protection cut out). charging it, pi on a usb-c wall charger for now. if it doesnt come back the cells might be dead

**access** -- beigi added my user to sudo / gpio / dialout / i2c. pigpiod starts on boot now (systemd, `-l` = local only), nothing in my scripts needs sudo. imu is on i2c bus 3 not 1 (software i2c on gpio 14/15)

**car checks** -- `check_access.sh` (groups, devices, pigpiod, imu) then `check_hw.py` (motor pins off, turn wheels by hand -> encoders, imu who_am_i, `spin` = 1 s per side wheels up). all 4 encoders count, imu at 0x68, all 4 motors spin. `forward.py` through the ros stack works (wheels up)

**motor tests** (`motor_tests.py`, car on the box, direct duty, no ros)
- min duty free wheel: starts turning at 33-36%, keeps turning down to 18%
- free wheel speed (avg of 4): 40% 13, 60% 19, 80% 22, 100% 27 rad/s (~0.87 m/s at the wheel). flattens out above 60%, prob the L298N drop
- spin down from 100%: coasts, stops in 1.1-1.35 s. dw/dt = -w/tau - a fit: tau 1.1-1.9 s, a ~13.5 rad/s^2, so dry friction is about as big as viscous
- encoder speed noise 0.0072 m/s rms at 40% (30 Hz windows)
- gyro at rest: noise 0.10 deg/s rms, z drift 0.000 deg/s over ~3 min

todo
- teleop, drive stream, follow tape (wheels up first, then floor)
- floor runs -> rolling resistance + min duty on the floor
- pi battery pack

### 12/09

goals:
- finish the measurements table + send it to beigi
- tape the rest of the 8
- rough strip + rolling resistance test
- overhead cam tracker

**measurements** -- table done, every row has a value or a note, sent to beigi. new: back emf ~0.50 V s/rad from the free wheel test (26.9 rad/s at 100% w/ ~13.5 V at the motor), stall torque / current from that

**track** -- taped the loops as straight pieces between dots, 8 per loop, every piece within 1/2 in of the real curve (same rule as the X). checked tip to tip + width w/ a tape measure. crossing angle comes out 71 deg on tape bc the X is straight pieces

**rough strip** -- 2 strips of a lab mat (3 x 11 in) on one arm of the X, one under each wheel path, black tape left showing for the camera

**coast down** (`coast_test.py`, car on the floor, 70% until 0.35 m/s then cut + coast, ~7 in total)
- tile: c_rr 0.055 / 0.052 -> 0.054
- mat (whole car on it): 0.066 / 0.065 -> 1.22x the tile. beigi ok w/ this mat
- first try at 45% didnt get up to speed in the 0.5 s, on the floor it speeds up way slower than wheels up

**overhead cam** -- `tracking/track_video.py`: video -> car path, cross track error vs the 8, per lap rms + lap time. aruco on the roof + 4 on the floor. on a made up test video: position 0.7 mm rms, heading 0.7 deg rms. plan is an iphone 16 at 4K60

todo
- pictures + following the 8 (teleop -> drive stream -> follow tape)
- overhead cam rig + first real video

### 12/10

goals:
- follow the 8 on the car + get a video
- poster graphics + poster (prints 12/11 am)

**setup** -- pi runs on the wifi now (`ControlSystems_5GHz`, autoconnects), ethernet not needed. only cable left is the usb-c power bc of the battery issue. camera on a cardboard mount, tilted ~23 deg down (got it from the tape width in a frame), lens ~0.20 m up, sees the floor from ~0.29 m ahead (level it only saw from 0.60 m)

**imu** -- stopped answering (nothing at 0x68), prob a loose wire. its driver then eats a whole cpu core so the camera dropped to 2-3 fps. ran the car stack w/o sensors for now (robot_control + camera only)

**camera follower** (`follow_tape.py`) -- keeps a map of the 8 and fits the tape it sees onto it so it ignores the other track + chair legs. best run got ~140 deg into the first loop on the tape. after a reboot the camera came up at 60 fps and the follower only got 4-8 fps -> not usable yet

**turn calibration** (`calib_turn.py`, one circle by wheel odom, r ~0.27 m)
- left: odom 361 deg, real ~320
- right: odom 362 deg, real ~320-325
- -> the car turns ~0.89 of what the wheels say (skid steer, tires scrub). same both ways

**old stack settings** (backups kept as `.bak_1210` / `.bak_1211`)
- `min_velocity` 0.38 -> 0.15 in `ros2_control.xacro`. below 0.38 the wheel speed got bumped up, so tight turns were impossible (min radius ~0.5 m)
- `angular.z.max_acceleration` 2.5 -> 10 in `rover_control.yaml`. at 2.5 the car started every turn ~0.6 s late + kept turning after. now ~0.35 s

**figure 8** (`follow_figure8.py`) -- pure pursuit on a stored map of the 8 + wheel odom, no camera. 0.89 turn correction, slows down in the tips. 2 full laps in 30 s, video taken
- est. cross track error (from its own odom, not the overhead cam): 44 mm rms, 95 mm max, same every lap
- this is open loop on the tape: nothing corrects drift, it only works bc the odom holds up for a couple laps

**stop** -- `stop.sh` turns the motor pins off + kills the drive scripts. worked on the box, but didnt reliably stop `follow_figure8.py` on the floor. fix + retest on the box

todo
- camera follower at full fps (drop frames / lower camera fps)
- fix stop.sh, fix the imu wire
- overhead cam video of the 8 -> real per lap error
