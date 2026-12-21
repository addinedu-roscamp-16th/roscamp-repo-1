#!/bin/bash
set -e
cd "$(dirname "$0")"
for tool in which awk basename cut tr id whoami date; do
 cp -L --remove-destination /usr/bin/$tool image/root/usr/bin/
done
cp -L /usr/lib/x86_64-linux-gnu/lib{readline.so.8,history.so.8,sigsegv.so.2,mpfr.so.6,gmp.so.10} image/root/usr/lib/x86_64-linux-gnu/ 2>/dev/null || :
rsync -a --delete work/install/ image/install/
cp ../ros_ws/hardware.py image/
sed -i "s@if p.is_char_device()@if (Path('/sys/class/video4linux') / p.resolve().name).exists()@" image/hardware.py
# Only test containers without a Docker gateway skip the extra listener.
sed -i "s/if port == 8080:/if port == 8080 and os.environ.get('FRYBOT_BRIDGE'):/;s/('172.17.0.1', port)/(os.environ['FRYBOT_BRIDGE'], port)/" image/install/lib/python3.12/site-packages/frybot_web/httpd.py
