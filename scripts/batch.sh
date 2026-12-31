#!/usr/bin/env bash
# Ulangi penerbangan beberapa kali dan catat satu baris per penerbangan ke runs/batch.tsv.
# Pemakaian (di host): scripts/batch.sh JUMLAH [argumen trial ...]   contoh: scripts/batch.sh 5 speed:=2.0
set -uo pipefail
cd "$(dirname "$0")/.."
count=$1; shift
for _ in $(seq "$count"); do
  if ./dronectl trial "$@" >runs/batch.log 2>&1; then result=selesai; else result=GAGAL; fi
  error=$(grep '^/vio/odometry' runs/batch.log | grep -oE '(jarak_m|rms_m|maks_m|akhir_m|yaw_maks_deg)=[^ ]*' | tr '\n' '\t')
  printf '%s\t%s\t%s\t%s\n' "$(date +%H:%M:%S)" "${*:-bawaan}" "$result" "$error" | tee -a runs/batch.tsv
done
