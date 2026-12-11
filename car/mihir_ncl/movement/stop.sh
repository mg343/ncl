#!/bin/bash
# emergency stop, run from the laptop (quotes matter, else the mac fills in ~):   ssh ncl-pi4 'bash ~/mihir_ncl/movement/stop.sh'
# 1) motor pins off right away straight through pigpiod (fwd/rev low, pwm 0)
# 2) stop the follower / teleop / drive scripts. ctrl+c first, then TERM (scripts started in the background ignore ctrl+c)
#    both ways they send v = 0 on the way out
# 3) pins off again in case something wrote them in between
# the car stack (robot_launch.py) stays up, it stops the wheels by itself 0.5 s after cmds stop anyway. no sudo
export PIGPIO_ADDR=::1
off() {
  for p in 12 13; do pigs p $p 0; done
  for p in 16 20 6 5; do pigs w $p 0; done
}
off
echo "motor pins off"
P="python3 .*(follow_tape|follow_figure8|calib_turn|teleop|drive_stream|forward)\.py"
pkill -INT -f "$P" && echo "sent ctrl+c to the drive script"
sleep 0.3
pkill -TERM -f "$P" && echo "sent TERM to the drive script"
off
echo "motor pins off again"
