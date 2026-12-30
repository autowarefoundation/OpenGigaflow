#!/bin/bash
# Write the replays of an `opengigaflow eval` run over Lanelet2 maps as Autoware rosbags, one split per map.
#
# Usage, in two steps:
#   (repository venv active)  data_utils/export_rollouts.sh convert <map_bin_dir> <sources_tsv> <output_root> <jobs>
#   (ROS 2 Humble or Jazzy and the Autoware message packages sourced)
#     data_utils/export_rollouts.sh export <replay_dir> <map_bin_dir> <sources_tsv> <holdout_txt> <output_root> <ego_count> <jobs> <min_ego_length_m>
#
# sources_tsv: "<site>\t<path to lanelet2_map.osm>" per map, the site name sanitized to [A-Za-z0-9_] being both
# the .bin name in map_bin_dir and the replay file prefix. Sites listed in holdout_txt go to the valid split.
# Each map is converted again to get its lane report; the export stops if the .bin differs from the evaluated one.
set -euo pipefail
MODE="$1"
REPO="$(cd "$(dirname "$0")/.." && pwd)"

if [[ "${MODE}" == "convert" ]]; then
  MAP_BIN_DIR="$2"
  SOURCES_TSV="$3"
  REPORT_DIR="$4/map_reports"
  JOBS="$5"
  mkdir -p "${REPORT_DIR}"
  awk -F'\t' '{name = $1; gsub(/[^A-Za-z0-9_]/, "_", name); print name "\t" $2}' "${SOURCES_TSV}" \
  | xargs -P "${JOBS}" -d '\n' -I{} bash -c '
    name=$(cut -f1 <<< "{}"); osm=$(cut -f2 <<< "{}")
    python3 "$0"/data_utils/lanelet2_to_map_bin.py "${osm}" "$1/${name}.bin" --no-cap-dead-ends \
      --report "$1/${name}.json" > "$1/${name}.log" 2>&1 || { echo "FAILED convert ${name}"; exit 1; }
    cmp -s "$1/${name}.bin" "$2/${name}.bin" || { echo "FAILED ${name}: converted .bin differs from the evaluated one"; exit 1; }' \
    "${REPO}" "${REPORT_DIR}" "${MAP_BIN_DIR}"
  exit 0
fi

[[ "${MODE}" == "export" ]] || { echo "unknown mode ${MODE}" >&2; exit 1; }
REPLAY_DIR="$2"
MAP_BIN_DIR="$3"
SOURCES_TSV="$4"
HOLDOUT_TXT="$5"
OUTPUT_ROOT="$6"
EGO_COUNT="$7"
JOBS="$8"
MIN_EGO_LENGTH_M="$9"
REPORT_DIR="${OUTPUT_ROOT}/map_reports"
mkdir -p "${OUTPUT_ROOT}/logs"
for replay in "${REPLAY_DIR}"/*.replay.zlib; do
  name=$(basename "${replay}" .replay.zlib)
  name=${name%%__seed_*}
  site=$(awk -F'\t' -v n="${name}" '{s = $1; gsub(/[^A-Za-z0-9_]/, "_", s); if (s == n) print $1}' "${SOURCES_TSV}")
  osm=$(awk -F'\t' -v n="${name}" '{s = $1; gsub(/[^A-Za-z0-9_]/, "_", s); if (s == n) print $2}' "${SOURCES_TSV}")
  [[ -n "${osm}" ]] || { echo "no source map for ${replay}" >&2; exit 1; }
  split=train
  if grep -qxF "${site}" "${HOLDOUT_TXT}"; then split=valid; fi
  printf '%s\t%s\t%s\t%s\n' "${replay}" "${name}" "$(dirname "${osm}")" "${split}"
done | xargs -P "${JOBS}" -d '\n' -I{} bash -c '
  IFS=$'"'"'\t'"'"' read -r replay name map_dir split <<< "{}"
  python3 "$0"/data_utils/replay_to_rosbag.py --replay "${replay}" --map_bin "$1/${name}.bin" \
    --map_report "$2/${name}.json" --map_dir "${map_dir}" --output_root "$3" --area_map_id "${name}" \
    --area_map_version_id "$(basename "${map_dir}")" --project_prefix sim --split "${split}" --sim_dt_s 0.3 \
    --ego_count "$4" --min_ego_duration_s 30 --min_ego_length_m "$5" --perception_range_m 150 --seed 0 \
    > "$3/logs/$(basename "${replay}" .replay.zlib).log" 2>&1 && echo "OK ${name} ${split}" || { echo "FAILED export ${replay}"; exit 1; }' \
  "${REPO}" "${MAP_BIN_DIR}" "${REPORT_DIR}" "${OUTPUT_ROOT}" "${EGO_COUNT}" "${MIN_EGO_LENGTH_M}"
