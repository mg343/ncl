# Handoff: NCL RC car

The previous student left no handoff documentation (no passwords, 3D print files, or notes), and the car sat idle for most of a year. This file exists so that never happens again. Keep it current; anyone taking over the car should be able to run it from this file alone.

Status: scaffold. To be filled during the hardware audit (see `hardware/audit.md`). Everything marked TBD is unknown until checked on the car.

11/24: partly filled in from the pi 4 backup (old code + configs)

## Overview

- 4 wheel diff drive rover (skid steer). NO steering servo, turns by spinning left/right wheels at diff speeds
- ROS 2 + ros2_control on the pi 4 (bottom pi)
- old code is in 2 github repos (also on the pi 4 under the old user):
  - `github.com/onurcalisir27/LearningAdaptive` - newer (aug-sep 2025), has a decent README. rover_hardware (pi 4 drivers), rover_control (controllers, self tuning regulator, nav2 stuff), rover_sim (gazebo)
  - `github.com/onurcalisir27/Beigi_ControlsResearch` - older (feb-jul 2025), branch `Autonomous-Vehicle`. hw tests, real_ws / sim_ws, object tracker
- theres a self tuning regulator (`rover_control/src/self_tuning_regulator.cpp`, RLS w/ forgetting factor) + `matlab/LSTR.m` but only ever ran on a sim inverted pendulum, never the car
- backup of the pi 4 home folder is local in `backup/rpi4/` (git ignored)

## Hardware inventory

| Part | Model | Connection | Status |
|---|---|---|---|
| Raspberry Pi 4 | TBD | eth to modem | works, main computer |
| Raspberry Pi 5 | TBD | TBD | not using (see below) |
| Depth camera | OAK-D Lite (from code) | usb | works, 30 fps (11/24) |
| Time-of-flight sensor | TBD | TBD | TBD |
| IMU | MPU6050 | i2c bus 3 (sw i2c, gpio 14/15) | worked 12/07, not answering 12/10 (see known issues) |
| Steering servo | none | - | car is diff drive, no servo |
| Drive motor / ESC | 4x DC w/ encoders + h-bridge, models TBD | gpio (pins below), same side motors wired together | wheels spin (11/24, car up on a box) |
| Battery | some ups board, TBD (old `battery/ups.py`) | TBD | TBD |

Measured: wheelbase 0.100 m, track width 0.240 m (tire center to center), mass 2.210 kg ready to run (12/07).

12/07:
- battery = waveshare UPS HAT (E) (from the old `~/Documents/battery` code), 4S li-ion (4x 21700), 14.8 V nominal / 16.8 V full. there are 2 of the same pack, one for the pi and one for the motors
- imu confirmed: MPU6050 at 0x68 on i2c bus 3 (see pi 4 setup)

numbers from old config, need to measure:
- wheel separation 0.24 m (comment next to it says 125 mm?? one of these is wrong)
- wheel radius 32.5 mm (encoder config says wheel diameter 0.205, doesnt match either)

## Wiring and power

- basic setup: eth cable from the bottom pi (pi 4) port to the modem
- pi 4 lights: solid red = power ok, green flashing = sd card activity
- pi 5 light (just one): green = running, solid red = powered but off/standby
- TBD: photos, how the pi 4 gets power
- 12/05 battery issue: battery box light came on but the pi 4 had no lights (not on the network). after messing w/ the battery side it powered up and everything came back (camera on usb, stream ok). not sure yet whats wrong w/ the battery / how its splitting power between the pi and everything else, needs looking into
- 12/07: the pi gets usb-c from its own pack (not the motor one). that pack wont turn the pi on anymore, prob drained (left on, protection cut out). charging it. for now the pi runs off a usb-c wall charger (5 V 3 A), works fine. if the pack doesnt come back after ~1 h charging the cells might be dead (sat drained for most of a year)

pins (BCM), from `LearningAdaptive/src/rover_hardware/description/ros2_control.xacro`, havent checked on the car:

| what | pins (fwd, rev, en/pwm) | notes |
|---|---|---|
| left motor | 16, 20, 12 | pwm 1700 Hz |
| right motor | 6, 5, 13 | pwm 1700 Hz |
| left front enc | 17, 4 | 1920 counts/rev |
| left back enc | 22, 27 | |
| right front enc | 23, 24 | |
| right back enc | 25, 8 | |

careful: `DiffDrivePi.cpp` has a different default pin map (encoders swapped L/R). the xacro one is whats actually loaded

## Pi 4 setup

- "bottom" pi
- old user: `beigi-raspi4`
- new user (11/24): `columbiacontrols`
- ip `192.168.1.11`
  ```
  ssh columbiacontrols@192.168.1.11
  ```
- network (checked 12/10): `192.168.1.11` is the **wifi** (`wlan0` on `ControlSystems_5GHz`, autoconnects on boot), so the laptop has to be on `ControlSystems_5GHz` too, not campus wifi. hostname `rpi4`
  - `eth0` = "Crossover Connection" `192.168.2.2`, only for a direct cable to a laptop. not needed, can be unplugged for runs
  - so the only cable left on the car is the usb-c power for the pi (battery issue)
- old code: `~/Projects/Beigi_ControlsResearch`, `~/LearningAdaptive` (both have build/ install/ so they got built on here)
- motors go through `pigpio`, need the `pigpiod` daemon running
- control loop 30 Hz, diff_drive_controller, PID per wheel (kp 4.5, ki ~0.95, kd 0.1)
- limits 1.0 m/s, 4 rad/s, accel 0.4 m/s^2. wheels wont move under ~0.38 m/s
- `cmd_vel` timeout 0.5 s -> car stops if commands stop (kind of a watchdog already)
- EKF = wheel odom + imu yaw rate. RTAB-Map for SLAM (old map `rtabmap.db` in old home)
- TBD: OS version, ROS distro, services/cron, does pigpiod start on boot

12/07 access + pigpiod setup:
- `columbiacontrols` is now in `sudo gpio dialout i2c` (beigi added). before that only `beigi-raspi4` could touch the gpio/i2c devices, so motors only worked if pigpiod was already running from his login
- dont run stuff as root. nothing in `car/mihir_ncl/` needs sudo
- pigpiod starts on boot now (systemd, set up once w/ sudo). `/etc/systemd/system/pigpiod.service`:
  ```
  [Unit]
  Description=pigpio daemon

  [Service]
  Type=forking
  ExecStart=/usr/local/bin/pigpiod -l

  [Install]
  WantedBy=multi-user.target
  ```
  then `sudo systemctl daemon-reload && sudo systemctl enable --now pigpiod`. check: `systemctl is-active pigpiod` -> active. undo: `sudo systemctl disable --now pigpiod` + delete the file
  - `-l` = only local programs can talk to it, not the network
- gotcha: w/ `-l` pigpiod only listens on ipv6 localhost (`[::1]:8888`), but pigs / python pigpio / the ros driver try `localhost` -> ipv4 -> "Can't connect to pigpio at localhost(8888)". fix (no sudo): `export PIGPIO_ADDR=::1` in `~/.bashrc`. the user had no `.bashrc`/`.profile` at all, so `~/.profile` is just `[ -f ~/.bashrc ] && . ~/.bashrc` so ssh logins load it
- i2c: bus 1 is off on this pi. `/boot/firmware/config.txt` has a software i2c on gpio 14/15 -> `/dev/i2c-3`, thats where the imu is (old driver default `/dev/i2c-3`). old battery code reads bus 1 so it doesnt work as is
- python `pigpio` + `smbus` already installed

## Pi 5 setup

- 11/24 decided not to use it. nothing on it we need, last guy only used the 4, and it doesnt get enough power on the car anyway. beigi agrees
- didnt back it up
- just in case: "top" pi, hostname `raspi5`, ubuntu 24.04.3 (aarch64), user `columbiacontrols`, was at `192.168.1.12`

## Pi 4 ↔ Pi 5 network

TBD. Planned: gigabit Ethernet crossover, Pi 5 sends steering/speed commands to Pi 4, watchdog on Pi 4 stops the car if commands stop. Record IPs, ports, message format.

- not doing this anymore since no pi 5

## Credentials and access

Never write the passwords themselves in this file or the repo.

- user `columbiacontrols` (pi 4, also exists on pi 5). pw = same as the ControlSystems lab wifi, ask beigi / mihir
- old pi 4 user `beigi-raspi4` is still there

## How to run the car

1. connect to modem (eth from pi 4 to modem), power on. solid red on pi 4 = ok
2. ssh in:
   ```
   ssh columbiacontrols@192.168.1.11
   ```
3. from the old README, havent tried yet:
   ```
   sudo pigpiod
   cd ~/LearningAdaptive && source install/setup.bash
   ros2 launch rover_hardware robot_launch.py   # motors + sensors + cam
   ```
   then teleop (`scripts/teleop.sh` in the old repo)
4. e-stop TBD. for now kill the launch / stop sending cmd_vel and it stops within 0.5 s

- 11/24: got the wheels spinning with the car up on a box. havent driven it on the floor yet
- 12/07: pigpiod starts on boot now, skip the `sudo pigpiod` line

hardware check (12/07), before running anything that moves (code in `car/mihir_ncl/movement/`):
```
bash ~/mihir_ncl/movement/check_access.sh      # groups, devices, pigpiod, imu. read only
python3 ~/mihir_ncl/movement/check_hw.py       # motor pins off, turn wheels by hand -> encoder counts, imu who_am_i
python3 ~/mihir_ncl/movement/check_hw.py spin  # + 1 s spin per side at 40%. CAR ON THE BOX
```
robot_launch.py cant be running at the same time (same pins)

- 12/07: all 4 motors spin, all 4 encoders count, imu reads. `forward.py` through robot_launch.py works (wheels up)
- careful starting robot_launch.py from a script in the background: ctrl+c (SIGINT) gets ignored there, and killing just the launch leaves its nodes running. stop the nodes too (ctrl+c each pid)

motor tests (12/07, car on the box, wheels free): `python3 ~/mihir_ncl/movement/motor_tests.py`, direct duty through pigpiod, no ros. raw counts in `movement/logs/`. motor battery charge not known (cant read the ups board, see pi 4 setup)

| what | value |
|---|---|
| min duty, free wheel | starts turning at 33-36%, keeps turning down to 18% (config min is 38%) |
| free wheel speed vs duty | 30% 0-7, 40% 13, 50% 17, 60% 19, 70% 21, 80% 22, 90% 24, 100% 27 rad/s (avg of 4 wheels) |
| at 100% | 25.2-28.4 rad/s per wheel = ~0.87 m/s at the wheel (old code assumed 1.0) |
| spin down from 100% | coasts, stops in 1.1-1.35 s. fit dw/dt = -w/tau - a: tau 1.1-1.9 s, a ~13.5 rad/s^2 (dry friction about as big as viscous) |
| encoder speed noise | 0.0072 m/s rms at 40% (30 Hz windows), 0.006-0.014 over 50-100% |
| gyro at rest | noise 0.10 deg/s rms (256 Hz bw), raw bias x y z 0.83 / 1.27 / -1.24 deg/s, z drift 0.000 deg/s over ~3 min |

- speed flattens out a lot above 60%, prob the L298N drop
- left back always a bit faster, right back a bit slower (~6% off the mean)

camera stream (11/24):
- `~/mihir_ncl/stream_video/run.sh` on the pi (code is in this repo under `car/mihir_ncl/`)
- starts the camera + a little mjpeg server, prints a link -> open it in a browser on the laptop
- ctrl+c once stops everything
- color image is 480x270 at 30 fps (old config shrinks it to go easy on the pi)

## Known issues

TBD.

- pi battery pack wont power the pi (12/07, see wiring and power). pi on a wall charger for now
- pigpiod only on ipv6 localhost, needs `PIGPIO_ADDR=::1` (see pi 4 setup)
- motor model # unknown, its under a 3d printed cap
- old stack settings changed 12/10 (backups next to them as `.bak_1210` / `.bak_1211`, in both `install/` and `src/` of `~/LearningAdaptive/.../rover_hardware`): `min_velocity` 0.38 -> 0.15 in `description/ros2_control.xacro` (tight turns), `angular.z.max_acceleration` / `min_acceleration` +-2.5 -> +-10 in `config/rover_control.yaml` (turns were ~0.6 s late)
- imu stopped answering 12/10 (nothing at 0x68 on i2c bus 3, was fine 12/07 + 12/09). probably a loose wire on gpio 14/15. not needed to follow the tape (camera + wheel odom), but the ekf / odom yaw needs it -> fix before anything that relies on odom (mapping, odom plots, the controllers)
