#!/bin/bash
# sileo.sh: the package manager (rootless Procursus bootstrap, Sileo, ElleKit) into /private/var/jb of the running phone, once per
# data partition. The packages come from their own servers (hakios/components/tweaks/tools/mk-jb.sh).
set -e
R=$(cd "$(dirname "$0")/.." && pwd); J=$R/hakios/components/tweaks/jb/root/var/jb
[ -d "$J" ] || PREINSTALL="debianutils launchctl preferenceloader" "$R/hakios/components/tweaks/tools/mk-jb.sh"
"$R/tools/put.sh" "$J" /private/var/jb
"$R/tools/p.sh" 'export PATH=/var/jb/usr/bin:/var/jb/usr/sbin:/var/jb/bin:/bin:/usr/bin
	mkdir -p /var/jb/var/mobile/Library/Caches /var/jb/var/mobile/Library/Preferences /var/jb/var/mobile/Documents /var/jb/var/lib/apt/sileolists/partial /var/mobile/tmp
	chown -R 501:501 /var/jb/var/mobile /var/jb/var/lib/apt/sileolists /var/mobile/tmp
	sh /var/jb/prep.sh; uicache -p /var/jb/Applications/Sileo.app; /hakios/bin/tweakset; sync' < /dev/null
echo "sileo.sh: Sileo is on the Home Screen; restart the phone once (tools/p.sh /hakios/bin/rb) for tweaks to load"
