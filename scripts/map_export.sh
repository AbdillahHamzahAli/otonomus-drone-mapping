#!/usr/bin/env bash
# Ekspor peta RTAB-Map ke .ply dan cetak ketelitiannya, dengan dan tanpa koreksi loop closure.
# Dijalankan di dalam container lewat: ./dronectl cloud [database.db]
set -euo pipefail
db="${1:-/project/runs/map/rtabmap.db}"
out="$(dirname "$db")"
[[ -s $db ]] || { echo "Belum ada peta: $db"; exit 1; }
rtabmap-info "$db" 2>/dev/null | grep -iE 'Sessions|Poses|Neighbor:|GlobalClosure|LocalSpaceClosure|LocalTimeClosure' || true
export QT_QPA_PLATFORM=offscreen
for mode in "0 peta" "3 peta_tanpa_koreksi"; do
  read -r opt name <<<"$mode"
  rtabmap-export --cloud --opt "$opt" --voxel 0.05 --decimation 4 --max_range 6 --output "$name" --output_dir "$out" "$db" \
    >"$out/export_$name.log" 2>&1 || { tail -5 "$out/export_$name.log"; exit 1; }
done
ls "$out"/*.ply
python3 /project/scripts/map_error.py "$out"/peta_cloud.ply "$out"/peta_tanpa_koreksi_cloud.ply
