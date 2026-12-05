# movement

car code for moving the rover, in order. copy to the pi: `scp -r car/mihir_ncl columbiacontrols@192.168.1.11:~/`

every script needs the car stack running in another terminal first (motors + sensors + camera, camera comes up ~15 s in):
```bash
source /opt/ros/humble/setup.bash && source ~/LearningAdaptive/install/setup.bash
ros2 launch rover_hardware robot_launch.py
```
(dont also run `stream_video/run.sh`, that starts its own camera)

then in the other terminal (same two `source` lines), from `~/mihir_ncl/movement`:

| step | script | what |
|---|---|---|
| 1 | `python3 forward.py` | drives forward 0.45 m/s for 2 s (~0.8 m), stops |
| 2 | `python3 teleop.py` | hold w a s d in the terminal, space stop, q quit |
| 3 | `python3 tape_stream.py` | stream to the laptop browser w/ tape detection drawn on (doesnt move) |
| 4 | `python3 drive_stream.py` | same stream + hold w a s d in the browser to drive |
| 5 | `python3 follow_tape.py` | follows the tape loop at 0.5 m/s until ctrl+c, stream shows what its doing |
| 6 | `python3 plot_run.py` | plots the newest `logs/run_*.csv` from 5: odom path, cross track error vs distance along the lap (laps overlaid), rms per lap |

- ctrl+c stops everything. if a script dies the car stops anyway 0.5 s after cmds stop (cmd_vel_timeout)
- stream: green = tape edges, red = path, yellow = steering target. right side = raw mask for tuning `DARK` / `CONTRAST` in `tape.py`
- camera has to be tilted down ~30-40 deg for 5 (level cant see the tape at the tips of the 8). set `CAM_PITCH` / `CAM_H` in `tape.py` to what it actually is
- test 1, 2, 5 w/ the wheels up first
- 3-5 and `stream_video` all use port 8080, run one at a time
- 5 logs every frame (odom pose, v/w cmd, cross track error to the tape, wheel pid) to `logs/`. lap = car comes back near its start pose. if odom drift makes it miss laps: `LAP=5.5 python3 plot_run.py`. copy logs back w/ `scp -r columbiacontrols@192.168.1.11:~/mihir_ncl/movement/logs .`
- overlay text `L 0.45/0.43 R ...` = the car's own wheel pid (cmd/measured m/s, from `/pid_debug`)

**how this sits on the old stack** (`~/LearningAdaptive`, previous student's, not changed)
- motors: `robot_control.launch.py` -> ros2_control diff_drive_controller (30 Hz) -> per wheel PI -> `DiffDrivePi` (pigpio, L298N, 1700 Hz pwm). we only publish `geometry_msgs/Twist` on `/rover_control/cmd_vel_unstamped`, same topic as the old `scripts/teleop.sh`. its `cmd_vel_timeout` 0.5 s is the watchdog
- wheel floor: duty = wheel speed cmd (+ PI), anything under 38% gets bumped to 38%, under 5% -> 0 (`min_velocity` 0.38 in `ros2_control.xacro`). so each wheel needs ~0.4 m/s or 0, thats why the speeds here arent lower
- odom: `/odometry/filtered` (ekf, wheels + imu yaw, from `sensors.launch.py`) if its up, else `/rover_control/odom` (wheels only, skid steer so yaw drifts more)
- camera: `camera.launch.py` -> OAK-D Lite color 1080p scaled 1/4 = 480x270, ~30 fps, `/color/image/compressed`. `/color/camera_info` is for 1280x720 (same 16:9), `tape.py` rescales it
- not used: `rover_control` (nav2 / str plugins, pendulum), `feedback_node`, `~/Projects/MotorController` (older standalone gpiod driver, 100 Hz software pwm, different pin wiring than the ros stack, dont mix them)
