#!/bin/sh
# Removes the DKMS-installed driver. Usage: sudo ./uninstall.sh
set -eu
NAME=snd-akai-eie-pro
VERSION=$(sed -n 's/^PACKAGE_VERSION="\(.*\)"/\1/p' "$(dirname "$0")/dkms.conf")
if [ "$(id -u)" -ne 0 ]; then
	echo "run as root: sudo $0" >&2
	exit 1
fi
if lsmod | grep -q '^snd_akai_eie_pro '; then
	rmmod snd_akai_eie_pro
fi
if dkms status -m "$NAME" -v "$VERSION" 2>/dev/null | grep -q .; then
	dkms remove -m "$NAME" -v "$VERSION" --all
fi
rm -rf "/usr/src/$NAME-$VERSION"
echo "Removed $NAME $VERSION."
