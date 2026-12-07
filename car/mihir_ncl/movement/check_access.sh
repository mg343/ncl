#!/bin/bash
# step 0: check i have the access the motors + imu need (sudo for pigpiod, gpio, dialout, i2c groups)
# read only. doesnt start/stop anything, doesnt touch any pins -> motors cant move
#
# how to run:
#   1. power the car, ssh in:   ssh columbiacontrols@192.168.1.11
#   2. if the groups just got added, log out + back in first (groups only update on a new login)
#   3. run:   bash ~/mihir_ncl/movement/check_access.sh
#   4. everything should say ok. no sudo anywhere
#   (copy it over from the mac first:  scp -r car/mihir_ncl/movement columbiacontrols@192.168.1.11:~/mihir_ncl/)

ok() { echo "  ok    $1"; }
no() { echo "  NO    $1"; BAD=1; }
BAD=0

echo "user: $(whoami)"
echo "groups: $(id -nG)"
echo ""

echo "groups"
for g in sudo gpio dialout i2c; do
  id -nG | grep -qw $g && ok "in $g" || no "not in $g"
done

echo "devices (read + write)"
for d in /dev/gpiochip0 /dev/gpiomem /dev/i2c-3; do
  if [ ! -e $d ]; then no "$d doesnt exist"
  elif [ -r $d ] && [ -w $d ]; then ok "$d"
  else no "$d  ($(stat -c '%U:%G %A' $d))"
  fi
done

echo "pigpiod"
which pigpiod >/dev/null && ok "pigpiod at $(which pigpiod)" || no "pigpiod not installed"

echo "pigpiod daemon"
if pgrep -x pigpiod >/dev/null; then
  ok "pigpiod running (pid $(pgrep -x pigpiod))"
  # pigs t = just reads the clock tick, no pins
  which pigs >/dev/null && (pigs t >/dev/null 2>&1 && ok "can talk to pigpiod" || no "pigpiod running but cant talk to it")
else
  no "pigpiod not running (should start on boot, needs the pigpiod service set up once)"
fi

echo "i2c (just looks for the chips, doesnt write)"
if which i2cdetect >/dev/null && [ -r /dev/i2c-3 ]; then
  # imu is on bus 3 (config.txt i2c-gpio overlay), 68 = MPU6050
  for a in 68; do
    i2cdetect -y -r 3 0x$a 0x$a 2>/dev/null | grep -qE " $a( |$)" && ok "found 0x$a" || no "nothing at 0x$a"
  done
else
  no "cant read i2c bus"
fi

echo ""
[ $BAD = 0 ] && echo "all good, can run check_hw.py next" || echo "something missing, see NO lines above"
