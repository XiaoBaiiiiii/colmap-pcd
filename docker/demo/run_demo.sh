#!/usr/bin/env bash
# Headless Colmap-PCD on the Smith Hall images: features, matches, registration to the LiDAR map, plain COLMAP on the
# same matches for comparison, and the evaluation.
#
# Environment: DATA=/data  OUT=/out  IMAGES=25_images  THREADS=3  MATCHER=exhaustive|sequential|preselect
#              (preselect, for the 450 images: exhaustive matching of the 1000 largest features per image, then full
#              matching of the BEST=25 best partners per image; exhaustive full matching takes about a day on 3 CPUs)
#              RUN=run1 (name of the output folder)  MAPPER_ARGS (extra options of the Colmap-PCD mapper)
#              WHOLE_MAP_BA=0 (1: then the optional batch adjustment of the README with refined intrinsics)
#              PLAIN=1 (0: no plain COLMAP)  EVAL_ARGS (extra options of evaluate.py)
#
# The exit code is 0 when the pipeline checks pass. The distance of the initial image to Table I is only printed; add
# EVAL_ARGS="--table1-limit" to make it count, as in the criterion of docker/REPLICATION_LOG.md.
set -euo pipefail
DATA=${DATA:-/data}
OUT=${OUT:-/out}
IMAGES=${IMAGES:-25_images}
THREADS=${THREADS:-3}
MATCHER=${MATCHER:-exhaustive}
RUN=${RUN:-run1}
PLAIN=${PLAIN:-1}
CLOUD=${CLOUD:-$DATA/pointcloud_with_norm.ply}
here=$(cd "$(dirname "$0")" && pwd)
export OMP_NUM_THREADS=$THREADS
db=$OUT/$IMAGES.db
img=$DATA/$IMAGES
run=$OUT/$IMAGES-$RUN
mkdir -p "$run/pcd"

step() { echo "[demo] $(date +%T) $*"; }

if [ ! -f "$db.features" ]; then
  step "SIFT features (CPU) of $(find "$img" -iname '*.jpg' | wc -l) images"
  rm -f "$db"
  colmap feature_extractor --database_path "$db" --image_path "$img" \
    --ImageReader.single_camera 1 --ImageReader.camera_model OPENCV \
    --ImageReader.camera_params "$(tr -d ' \n' < "$DATA/intrinsics.txt")" \
    --SiftExtraction.use_gpu 0 --SiftExtraction.num_threads "$THREADS" > "$run/features.log" 2>&1
  touch "$db.features"
fi
if [ ! -f "$db.matches" ]; then
  step "matching: $MATCHER (CPU)"
  if [ "$MATCHER" = preselect ]; then
    small=$OUT/$IMAGES-small.db
    python3 "$here/select_pairs.py" reduce "$db" "$small"
    colmap exhaustive_matcher --database_path "$small" --SiftMatching.use_gpu 0 \
      --SiftMatching.num_threads "$THREADS" > "$run/matching_small.log" 2>&1
    python3 "$here/select_pairs.py" pairs "$small" "$OUT/$IMAGES-pairs.txt" "${BEST:-25}"
    step "full matching of $(wc -l < "$OUT/$IMAGES-pairs.txt") pairs"
    colmap matches_importer --database_path "$db" --match_list_path "$OUT/$IMAGES-pairs.txt" --match_type pairs \
      --SiftMatching.use_gpu 0 --SiftMatching.num_threads "$THREADS" > "$run/matching.log" 2>&1
  else
    colmap "${MATCHER}_matcher" --database_path "$db" --SiftMatching.use_gpu 0 \
      --SiftMatching.num_threads "$THREADS" > "$run/matching.log" 2>&1
  fi
  touch "$db.matches"
fi

# The tool starts from image id 1. With several CPU extraction threads the ids need not follow the file names, so
# look up the id of the first file.
first=$(python3 "$here/evaluate.py" first-id "$db")
step "Colmap-PCD mapper, initial image id $first"
start=$(date +%s)
# shellcheck disable=SC2086
colmap mapper --database_path "$db" --image_path "$img" --output_path "$run/pcd" \
  --Mapper.lidar_pointcloud_path "$CLOUD" --Mapper.init_image_id1 "$first" \
  --Mapper.num_threads "$THREADS" ${MAPPER_ARGS:-} > "$run/pcd.log" 2>&1 || step "mapper exit code $?"
step "Colmap-PCD mapper finished after $(($(date +%s) - start)) s"

plain_arg=()
if [ "$PLAIN" = 1 ]; then
  mkdir -p "$run/plain"
  step "plain COLMAP (same binary and matches, LiDAR off)"
  colmap mapper --database_path "$db" --image_path "$img" --output_path "$run/plain" \
    --Mapper.if_add_lidar_constraint 0 --Mapper.if_add_lidar_corresponding 0 \
    --Mapper.init_image_id1 "$first" --Mapper.num_threads "$THREADS" > "$run/plain.log" 2>&1 ||
    step "plain mapper exit code $?"
  plain_arg=(--plain "$run/plain/0")
fi

step "evaluation"
# shellcheck disable=SC2086
python3 "$here/evaluate.py" evaluate --model "$run/pcd/0" --log "$run/pcd.log" --cloud "$CLOUD" \
  --pose-ply "$run/pose.ply" "${plain_arg[@]}" ${EVAL_ARGS:-} | tee "$run/evaluation.txt"

if [ "${WHOLE_MAP_BA:-0}" = 1 ]; then
  step "optional: whole-map bundle adjustment with refined intrinsics (not part of the result above)"
  mkdir -p "$run/whole_map_ba"
  whole_map_ba --input_path "$run/pcd/0" --output_path "$run/whole_map_ba" \
    --Mapper.lidar_pointcloud_path "$CLOUD" --BundleAdjustment.if_add_lidar_constraint 1 \
    --BundleAdjustment.refine_focal_length 1 --BundleAdjustment.refine_principal_point 1 \
    --BundleAdjustment.refine_extra_params 1 > "$run/whole_map_ba.log" 2>&1
  # shellcheck disable=SC2086
  python3 "$here/evaluate.py" evaluate --model "$run/whole_map_ba" --log "$run/whole_map_ba.log" --cloud "$CLOUD" \
    --pose-ply "$run/pose_whole_map_ba.ply" ${EVAL_ARGS:-} | grep -v "PIPELINE:"
fi
grep -q "PIPELINE: OK" "$run/evaluation.txt"
