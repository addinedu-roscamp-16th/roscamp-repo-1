#!/bin/bash
# Offline Ubuntu 24.04 amd64 runtime from installed ROS Jazzy and Ubuntu packages.
set -eo pipefail
cd "$(dirname "$0")"
r=$(mktemp -d "$PWD/stage.XXXXXX")
mkdir -p "$r"/{usr/bin,usr/lib,usr/lib64,etc,opt,home/ane,tmp,run,var/tmp}
chmod 755 "$r"
chmod 1777 "$r"/{tmp,var/tmp}
for d in bin lib lib64; do ln -s usr/$d "$r/$d"; done
echo 'ane:x:1000:1000:ane:/home/ane:/bin/bash' > "$r/etc/passwd"
echo 'ane:x:1000:' > "$r/etc/group"
cp -L /usr/share/zoneinfo/Asia/Seoul "$r/etc/localtime"
rsync -aR --exclude=__pycache__ --exclude='*.a' --exclude='/opt/ros/jazzy/src/' --exclude='/opt/ros/jazzy/include/' \
 /opt/ros/jazzy /usr/bin/{bash,dash,sh,cat,dirname,env,head,sort,grep,sed,uname,readlink,realpath,ls,python3,python3.12,sleep,mkdir,find,which} \
 /usr/lib/python3.12 /usr/lib/python3/dist-packages /usr/share/zoneinfo /etc/{mime.types,os-release,nsswitch.conf} /usr/lib/os-release "$r/"
cp -L /lib64/ld-linux-x86-64.so.2 "$r/usr/lib64/"
source /opt/ros/jazzy/setup.bash
# Resolve distro SONAME aliases, including BLAS alternatives.
{
 find /usr/lib/python3.12/lib-dynload /usr/lib/python3/dist-packages/{numpy,PIL,yaml,lxml} -name '*.so'
 echo /usr/lib/python3/dist-packages/cv2*.so
 find /opt/ros/jazzy/lib -maxdepth 1 -name '*.so' -type f
 find /opt/ros/jazzy/lib/{tf2_ros,robot_state_publisher} -type f -executable
 find "$r/usr/bin" -type f
} | xargs -d '\n' -n 40 ldd 2>/dev/null | awk '$2=="=>" && $3~/^\/(usr\/)?lib\//{print $3}' |sort -u > libs.txt || true
while read -r lib; do
 out="$r/usr/lib/${lib#*/lib/}"
 mkdir -p "$(dirname "$out")"
 cp -L "$lib" "$out"
done < libs.txt
cp -a /usr/lib/x86_64-linux-gnu/{libnss_*.so.2,libgcc_s.so.1} "$r/usr/lib/x86_64-linux-gnu/"
if [ -d image/root ]; then mv image/root "old-root-$(date +%s)"; fi
mv "$r" image/root
wc -l libs.txt
du -sh image/root
