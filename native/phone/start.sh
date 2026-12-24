#!/system/bin/sh
# On the phone, as root:  sh /data/local/scanner/start.sh        live scanner (cameras + Nano on the hub)
#                         sh /data/local/scanner/start.sh demo   plays a recorded scan, no hardware needed
#                         sh /data/local/scanner/start.sh lan    live scanner, page also reachable from other devices on the Wi-Fi
#                         sh /data/local/scanner/start.sh stop
cd /data/local/scanner || exit 1
P=$(pidof scanner); if [ -n "$P" ]; then kill $P; for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do pidof scanner >/dev/null || break; sleep 0.5; done; fi   # plain kill: it saves a running scan and turns the lasers off
[ "$1" = stop ] && { echo stopped; exit 0; }
z=$(date +%z); case $z in -*) s=+;; *) s=-;; esac; z=${z#?}; export TZ="LOC$s${z%??}:${z#??}"       # local time for the folder names
[ "$1" = demo ] && R="--replay demo --pace 50"
[ "$1" = lan ] && R="--lan"
nohup ./scanner --calib calib.txt --www www --scans /data/media/0/Scans --exports /data/media/0/Download $R > log.txt 2>&1 < /dev/null &
sleep 1; pidof scanner >/dev/null || { cat log.txt; exit 1; }
echo "running: open http://localhost:8765 in the browser (log: /data/local/scanner/log.txt)"
