# cycle.sh: IMS and the radio off, then on again and registered (no code needed)
cd "$(dirname "$0")/../.."; export P_USB=1
timeout 20 tools/p.sh 'M=/private/var/root/mdm; $M 2 245=d38:010200; $M 1 245=d3a:0101' > /dev/null 2>&1 < /dev/null
NOPIN=1 bash tools/modem/net.sh
