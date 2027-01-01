#!/usr/bin/env bash
# Satu penerbangan penuh tanpa jendela, lalu cetak galat VIO terhadap posisi asli.
# Dijalankan di dalam container lewat: ./dronectl trial [speed:=1.5 nav:=shadow map:=true ...]
# explore:=true menjelajah sendiri, bukan mengikuti rute.
# map:=true menjalankan RTAB-Map selama terbang, lalu mencetak ketelitian petanya ($out/map).
# TRIAL_BAG=stereo juga merekam kamera stereo (18 MB/detik) untuk replay_vio.sh; TRIAL_BAG=full ditambah gambar warna
# dan depth (sekitar 85 MB/detik) untuk menguji pemetaan tanpa terbang.
set -uo pipefail
sim_args=(); fly_args=(); mapping=; launch=fly
for arg in "$@"; do
  [[ $arg == world:=* || $arg == nav:=* ]] && sim_args+=("$arg")
  [[ $arg == world:=* || $arg == speed:=* ]] && fly_args+=("$arg")
  [[ $arg == max_*:=* ]] && fly_args+=("$arg")
  [[ $arg == map:=true ]] && mapping=1
  [[ $arg == explore:=true ]] && launch=explore
done
[[ $launch == explore ]] && limit=1200 || limit=300
limit="${TRIAL_TIMEOUT:-$limit}"
set -m   # tiap proses latar punya grup sendiri dan tetap menerima SIGINT
out="${TRIAL_DIR:-/project/runs/trial}"
mkdir -p "$out"
rm -rf "$out/bag" "$out/fly.log"

ros2 launch drone_mapping sim.launch.py headless:=true "${sim_args[@]}" >"$out/sim.log" 2>&1 &
sim=$!
fly=
bag=
map=
stop() {   # SIGINT, lalu tunggu sampai 10 detik
  [[ -n $1 ]] || return
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 20); do kill -0 -- "-$1" 2>/dev/null || return; sleep 0.5; done
  kill -KILL -- "-$1" 2>/dev/null
}
cleanup() { stop "$fly"; stop "$map"; stop "$bag"; stop "$sim"; }
trap cleanup EXIT

for _ in $(seq 60); do
  grep -q 'Ready for takeoff' "$out/sim.log" && break
  kill -0 $sim 2>/dev/null || { echo 'Simulasi berhenti:'; tail -20 "$out/sim.log"; exit 1; }
  sleep 1
done
topics=(/clock /ground_truth /fmu/out/vehicle_odometry /fmu/out/sensor_combined /vio/odometry /pilot_state)
[[ ${TRIAL_BAG:-} == stereo || ${TRIAL_BAG:-} == full ]] && topics+=(/stereo/left /stereo/right)
[[ ${TRIAL_BAG:-} == full ]] && topics+=(/camera/image /camera/depth_image /camera/camera_info)
ros2 bag record -s mcap -o "$out/bag" --max-cache-size 500000000 --topics "${topics[@]}" >"$out/bag.log" 2>&1 &
bag=$!
if [[ -n $mapping ]]; then
  ros2 launch drone_mapping map.launch.py headless:=true database:="$out/map/rtabmap.db" >"$out/map.log" 2>&1 &
  map=$!
fi
sleep 3
ros2 launch drone_mapping $launch.launch.py "${fly_args[@]}" >"$out/fly.log" 2>&1 &
fly=$!
for i in $(seq "$limit"); do
  grep -q 'status: DONE' "$out/fly.log" && break
  if ((i == 20)) && ! grep -q 'status: TAKEOFF' "$out/fly.log"; then
    echo 'Drone tidak lepas landas dalam 20 detik.'; break
  fi
  sleep 1
done
grep -E 'status: [^HR]|tercapai|tujuan|JELAJAH|terhalang|hilang|tidak ada jalur|Error|error' "$out/fly.log" | sed -E 's/^\[([a-z_A-Z.]+-[0-9]+)\] \[[A-Z]+\] \[([0-9.]+)\] /\2 /'
grep -E 'VIO hilang|VIO pulih' "$out/sim.log"
# Dinilai sebelum dihentikan: node Python kadang mencetak Traceback saat menerima SIGINT
failed=
if grep -qE 'posisi hilang|tidak ada jalur|Traceback' "$out/fly.log" || ! grep -q 'status: DONE' "$out/fly.log"; then failed=1; fi
stop "$fly"; fly=
stop "$map"; map=
stop "$bag"; bag=
[[ -n $mapping ]] && bash /project/scripts/map_export.sh "$out/map/rtabmap.db"
python3 /project/scripts/nav_error.py "$out/bag"
if [[ -n $failed ]]; then
  echo "TIDAK SELESAI, lihat $out/*.log"; exit 1
fi
