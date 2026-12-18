#!/bin/sh
# Installs the driver with DKMS so it is rebuilt for new kernels.
# Usage: sudo ./install.sh
set -eu
NAME=snd-akai-eie-pro
VERSION=$(sed -n 's/^PACKAGE_VERSION="\(.*\)"/\1/p' "$(dirname "$0")/dkms.conf")
SRC=/usr/src/$NAME-$VERSION
HERE=$(cd "$(dirname "$0")" && pwd)

if [ "$(id -u)" -ne 0 ]; then
	echo "run as root: sudo $0" >&2
	exit 1
fi
command -v dkms >/dev/null || { echo "dkms is missing: apt install dkms" >&2; exit 1; }

# A module loaded by hand (insmod) would block the installed one.
if lsmod | grep -q '^snd_akai_eie_pro '; then
	rmmod snd_akai_eie_pro
fi
if dkms status -m "$NAME" -v "$VERSION" 2>/dev/null | grep -q .; then
	dkms remove -m "$NAME" -v "$VERSION" --all
fi
rm -rf "$SRC"
mkdir -p "$SRC"
cp "$HERE/snd-akai-eie-pro.c" "$HERE/Kbuild" "$HERE/Makefile" "$HERE/dkms.conf" "$SRC/"
dkms add -m "$NAME" -v "$VERSION"
dkms build -m "$NAME" -v "$VERSION"
dkms install -m "$NAME" -v "$VERSION"
modprobe snd-akai-eie-pro
echo "Installed $NAME $VERSION. It loads automatically when the EIE Pro is connected."
