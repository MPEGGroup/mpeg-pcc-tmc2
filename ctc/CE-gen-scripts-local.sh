# The copyright in this software is being made available under the BSD
# Licence, included below.  This software may be subject to other third
# party and contributor rights, including patent rights, and no such
# rights are granted under this licence.
#
# Copyright (c) 2026, ISO/IEC
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright
#   notice, this list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright
#   notice, this list of conditions and the following disclaimer in the
#   documentation and/or other materials provided with the distribution.
#
# * Neither the name of the ISO/IEC nor the names of its contributors
#   may be used to endorse or promote products derived from this
#   software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

#!/bin/bash
set -euo pipefail

declare -A ENABLE_SEQs
declare -A UNCOMPRESSED_DATA_PATHs
declare -A COLMAP_DIRs
declare -A RESOLUTIONS
declare -A START_FRAME_NR
declare -A AVAILABLE_FRAMES
declare -A MEMORY_VPCC
declare -A MEMORY_MMETRIC

# ==================================================================================================
# Experiment settings
# ==================================================================================================

JOBNAME="V-PCC-GS"
JOBNAMECASE=$1
AUTO_RUN=2                 # 0:off, 1:run_local, 2:run_slurm 
LENGTHS=(1F NF)                # Valid values for LENGTHS are (1F), (NF), or (1F NF)
CODINGS=(C2)             # Valid values for CODINGS are (C2), (CW), or (C2 CW)
KEEP_INTERMEDIATE_FILES=1   # 0: reduce diskspace, or 1: keep intermediate files
GENERATE_PNGs=0             # 0 or 1
USE_JITTERED_METRIC_CAMERAS=0 # 0: use original COLMAP .bin cameras for metric headers, 1: use jittered .txt cameras
: "${EXPERIMENT_MODE:=4}"   # 0: mandatory, 1: all, 2: man_with_fruit_tracked only, 3: subset, 4: plant only, 5: CTC changes
: "${METRICS_THREADS:=8}"   # Number of threads for mpeg-gsc-metrics (optimize for your system resources)
V3C_PARSER_CHECK=1          # 0: disable , 1: enable - check HLS of encoded bitstreams
CONFORMANCE=1               # 0: disable , 1: enable - create conformance files and check them at decoder
# Custom time format to improve platform independence of parsing time results
TIME="/usr/bin/time -f 'user_time=%U wall_time=%E max_rss_KB=%M exit_status=%x'"

# ==================================================================================================
# Decoder settings
# ==================================================================================================

LOD_TARGET_DECODER=0            # 0: disable LoD, Binary LoD mask: 1: only L0, 2: only L1, 3: L0 + L1, 4: only L2, etc. Use 255 to select all levels.

# ==================================================================================================
# Base directories
#
# Use environment variables to override default values
# ==================================================================================================
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &>/dev/null && pwd)
: "${DATASET_DIR:=/mnt/NGC/DATASET/GSC/CTC}"
: "${JITTER_POSES_DIR:=/mnt/NGC2/MPEG156/V-PCC_AMD/jitteredViews}"
: "${METRIC_DIR:=/mnt/NGC2/MPEG157/V-PCC/mpeg-gsc-metrics/build/Release/bin}"
: "${GSCTOOL_DIR:=/mnt/NGC2/MPEG157/V-PCC/mpeg-gsc-tools}"
: "${CAMERAPOS_DIR:=$GSCTOOL_DIR/gsTools/build/msvc/Release/bin}"
: "${IMP_DIR:=/mnt/NGC2/MPEG157/V-PCC/mpeg-gsc-importance/build/Release/bin}"
: "${TMC_DIR:=$SCRIPT_DIR/..}"
: "${BASE_OUTPUT:=$TMC_DIR/CE}"
: "${PYTHON:=python3}"

SCRIPT_PATH="$(readlink -f "$0" 2>/dev/null || realpath "$0")"
: "${SCRIPT_DIR:=$(dirname "$SCRIPT_PATH")}"

# ==================================================================================================
# Datasets
# ==================================================================================================

SEQUENCES=(
 "bartender_tracked"
 "bartender_sh0"
 "bartender_semitracked"
 "cinema_tracked"
 "cinema_semitracked"
 "breakfast_tracked"
 "breakfast_semitracked"
 "breakfast_untracked"
 "trio"
 "makeup"
 "musical"
 "manwithfruit_tracked"
 "lego_ferrari"
 "lego_bugatti"
 "cricket_player"
 "plant"
 "solo_tango_female"
 "solo_tango_male"
 "tango_duo"
 "tennis_player"
 "library"
 "flowerdance"
 "gymnast"
 "corsair"
)

# ==================================================================================================
# Enable sequences for the experiment
# ==================================================================================================

# By default mandatory sequences are enabled (1), and optional sequences are disabled (0). Currently
# there are no optional sequences in the CTC, but that may change, so do not simplify this part:
ENABLE_SEQs[bartender_tracked]=1
ENABLE_SEQs[bartender_sh0]=1
ENABLE_SEQs[bartender_semitracked]=1
ENABLE_SEQs[cinema_tracked]=1
ENABLE_SEQs[cinema_semitracked]=1
ENABLE_SEQs[breakfast_tracked]=1
ENABLE_SEQs[breakfast_semitracked]=1
ENABLE_SEQs[breakfast_untracked]=1
ENABLE_SEQs[trio]=1
ENABLE_SEQs[makeup]=1
ENABLE_SEQs[musical]=1
ENABLE_SEQs[manwithfruit_tracked]=1
ENABLE_SEQs[lego_ferrari]=1
ENABLE_SEQs[lego_bugatti]=1
ENABLE_SEQs[cricket_player]=1
ENABLE_SEQs[plant]=1
ENABLE_SEQs[solo_tango_female]=1
ENABLE_SEQs[solo_tango_male]=1
ENABLE_SEQs[tango_duo]=1
ENABLE_SEQs[tennis_player]=1
ENABLE_SEQs[library]=1
ENABLE_SEQs[flowerdance]=1
ENABLE_SEQs[gymnast]=1
ENABLE_SEQs[corsair]=1

if [ $EXPERIMENT_MODE -eq 1 ]; then
    for SEQ in "${!ENABLE_SEQs[@]}"; do
        ENABLE_SEQs[$SEQ]=1
    done
    JOBNAME="$JOBNAME-all"
elif [ $EXPERIMENT_MODE -eq 2 ]; then
    for SEQ in "${!ENABLE_SEQs[@]}"; do
        ENABLE_SEQs[$SEQ]=0
    done
    ENABLE_SEQs[manwithfruit_tracked]=1
    JOBNAME="$JOBNAME-manwithfruit"
elif [ $EXPERIMENT_MODE -eq 3 ]; then
    ENABLE_SEQs[musical]=0
    ENABLE_SEQs[library]=0
    ENABLE_SEQs[flowerdance]=0
    ENABLE_SEQs[gymnast]=0
    JOBNAME="$JOBNAME-subset"
elif [ $EXPERIMENT_MODE -eq 4 ]; then
    for SEQ in "${!ENABLE_SEQs[@]}"; do
        ENABLE_SEQs[$SEQ]=0
    done
    ENABLE_SEQs[plant]=1
    JOBNAME="$JOBNAME-plant"
elif [ $EXPERIMENT_MODE -eq 5 ]; then
    for SEQ in "${!ENABLE_SEQs[@]}"; do
        ENABLE_SEQs[$SEQ]=0
    done
    ENABLE_SEQs[bartender_sh0]=1
    JOBNAME="$JOBNAME-bartender_sh0"
fi

# ==================================================================================================
# Source data locations (uncompressed PLYs and COLMAP data locatiosn per JEE 6.1)
# ==================================================================================================
METRIC_IMAGE_FILE="images.bin"
METRIC_CAMERA_FILE="cameras.bin"
if [ $USE_JITTERED_METRIC_CAMERAS -eq 1 ]; then
    METRIC_IMAGE_FILE="images.txt"
    METRIC_CAMERA_FILE="cameras.txt"
    declare -A JITTER_COLMAP_DIRs
fi


for SEQ in "${SEQUENCES[@]}"; do
    UNCOMPRESSED_DATA_PATHs[$SEQ]="$DATASET_DIR/$SEQ/plys/frame_%04i.ply"
    COLMAP_DIRs[$SEQ]="$DATASET_DIR/$SEQ/colmap_data"
    if [ $USE_JITTERED_METRIC_CAMERAS -eq 1 ]; then
        JITTER_COLMAP_DIRs[$SEQ]="$JITTER_POSES_DIR/$SEQ/colmap_data"
    fi
done

# ==================================================================================================
# Start frame numbers and available frames (per CTC)
# ==================================================================================================

for SEQ in "${SEQUENCES[@]}"; do
    START_FRAME_NR[$SEQ]=0
    AVAILABLE_FRAMES[$SEQ]=1
done

START_FRAME_NR[manwithfruit_tracked]=81
START_FRAME_NR[gymnast]=200
AVAILABLE_FRAMES[bartender_tracked]=32
AVAILABLE_FRAMES[bartender_sh0]=32
AVAILABLE_FRAMES[bartender_semitracked]=32
AVAILABLE_FRAMES[cinema_tracked]=32
AVAILABLE_FRAMES[cinema_semitracked]=32
AVAILABLE_FRAMES[breakfast_tracked]=32
AVAILABLE_FRAMES[breakfast_semitracked]=32
AVAILABLE_FRAMES[breakfast_untracked]=32
AVAILABLE_FRAMES[makeup]=32
AVAILABLE_FRAMES[musical]=32
AVAILABLE_FRAMES[trio]=32
AVAILABLE_FRAMES[manwithfruit_tracked]=32

# ==================================================================================================
# Reference view resolutions (per CTC)
# ==================================================================================================

RESOLUTIONS[bartender_tracked]="1920x1080"
RESOLUTIONS[bartender_sh0]="1920x1080"
RESOLUTIONS[bartender_semitracked]="1920x1080"
RESOLUTIONS[cinema_tracked]="1920x1080"
RESOLUTIONS[cinema_semitracked]="1920x1080"
RESOLUTIONS[breakfast_tracked]="1920x1080"
RESOLUTIONS[breakfast_semitracked]="1920x1080"
RESOLUTIONS[breakfast_untracked]="1920x1080"
RESOLUTIONS[trio]="1920x1080"
RESOLUTIONS[makeup]="1920x1080"
RESOLUTIONS[musical]="1920x1080"
RESOLUTIONS[manwithfruit_tracked]="3840x2160"
RESOLUTIONS[lego_ferrari]="4594x5514"
RESOLUTIONS[lego_bugatti]="3852x2868"
RESOLUTIONS[cricket_player]="4520x2540"
RESOLUTIONS[plant]="2954x3968"
RESOLUTIONS[solo_tango_female]="4534x2542"
RESOLUTIONS[solo_tango_male]="4528x2544"
RESOLUTIONS[tango_duo]="4522x2538"
RESOLUTIONS[tennis_player]="4518x2540"
RESOLUTIONS[library]="3793x2131"
RESOLUTIONS[flowerdance]="2456x2054"
RESOLUTIONS[gymnast]="2456x2054"
RESOLUTIONS[corsair]="2000x1294" # TODO(BK): Not all images have exactly the same resolution
# ===============================
# MEMORY_VPCC
# ===============================
MEMORY_VPCC[bartender_tracked]="4G"
MEMORY_VPCC[bartender_sh0]="4G"
MEMORY_VPCC[bartender_semitracked]="4G"
MEMORY_VPCC[cinema_tracked]="4G"
MEMORY_VPCC[cinema_semitracked]="4G"
MEMORY_VPCC[breakfast_tracked]="4G"
MEMORY_VPCC[breakfast_semitracked]="4G"
MEMORY_VPCC[breakfast_untracked]="4G"
MEMORY_VPCC[breakdance_untracked]="4G"
MEMORY_VPCC[trio]="1G"
MEMORY_VPCC[makeup]="1G"
MEMORY_VPCC[musical]="1G"
MEMORY_VPCC[manwithfruit_tracked]="500M"
MEMORY_VPCC[lego_ferrari]="2G"
MEMORY_VPCC[lego_bugatti]="2G"
MEMORY_VPCC[cricket_player]="2G"
MEMORY_VPCC[plant]="1G"
MEMORY_VPCC[solo_tango_female]="1G"
MEMORY_VPCC[solo_tango_male]="1G"
MEMORY_VPCC[tango_duo]="2G"
MEMORY_VPCC[tennis_player]="1G"
MEMORY_VPCC[library]="15G"
MEMORY_VPCC[flowerdance]="8G"
MEMORY_VPCC[gymnast]="8G"
MEMORY_VPCC[corsair]="8G"

# ===============================
# MEMORY_MMETRIC
# ===============================
MEMORY_MMETRIC[bartender_tracked]="1G"
MEMORY_MMETRIC[bartender_sh0]="1G"
MEMORY_MMETRIC[bartender_semitracked]="1G"
MEMORY_MMETRIC[cinema_tracked]="1G"
MEMORY_MMETRIC[cinema_semitracked]="1G"
MEMORY_MMETRIC[breakfast_tracked]="1G"
MEMORY_MMETRIC[breakfast_semitracked]="1G"
MEMORY_MMETRIC[breakfast_untracked]="1G"
MEMORY_MMETRIC[breakdance_untracked]="1G"
MEMORY_MMETRIC[trio]="1G"
MEMORY_MMETRIC[makeup]="1G"
MEMORY_MMETRIC[musical]="1G"
MEMORY_MMETRIC[manwithfruit_tracked]="1G"
MEMORY_MMETRIC[lego_ferrari]="3G"
MEMORY_MMETRIC[lego_bugatti]="2G"
MEMORY_MMETRIC[cricket_player]="2G"
MEMORY_MMETRIC[plant]="2G"
MEMORY_MMETRIC[solo_tango_female]="2G"
MEMORY_MMETRIC[solo_tango_male]="2G"
MEMORY_MMETRIC[tango_duo]="2G"
MEMORY_MMETRIC[tennis_player]="2G"
MEMORY_MMETRIC[library]="5G"
MEMORY_MMETRIC[flowerdance]="2G"
MEMORY_MMETRIC[gymnast]="2G"
MEMORY_MMETRIC[corsair]="2G"

# ==================================================================================================
# Calculate derived values
# ==================================================================================================
METRIC="$METRIC_DIR/mpeg-gsc-metrics"
CAMERAPOS_BIN="$CAMERAPOS_DIR/gstools"
CFG_PATH="$TMC_DIR/cfg/gs4"
IMP_BIN="$IMP_DIR/importance-scores"
TMC_ENC_BIN="$TMC_DIR/bin/PccGs4AppEncoder"
TMC_DEC_BIN="$TMC_DIR/bin/PccAppDecoder"
V3C_PARSER_BIN="$TMC_DIR/bin/parse_v3c_sample_stream"
PARSER_SCRIPT="$SCRIPT_DIR/gsc_parse_vpcc_results.py"
EXTRACT_IMAGES_SCRIPT="$SCRIPT_DIR/extract_images.py"

# ==================================================================================================
# Validate input files
# ==================================================================================================

for SEQ in "${SEQUENCES[@]}"; do
    if [ "${ENABLE_SEQs[$SEQ]}" -ne 1 ]; then
        echo "⏭️ Skipping disabled $SEQ"
        continue
  fi
    REQUIRED_FRAMES=0

    for LENGTH in "${LENGTHS[@]}"; do
        case $LENGTH in
            "1F") if (( REQUIRED_FRAMES < 1 )); then REQUIRED_FRAMES=1; fi ;;
            "NF") if (( REQUIRED_FRAMES < 32 && 32 <= AVAILABLE_FRAMES[$SEQ] )); then REQUIRED_FRAMES=32; fi ;;
            *) echo "Unknown length variant: $LENGTH"; exit 1 ;;
        esac
    done
    for ((i = START_FRAME_NR[$SEQ]; i < START_FRAME_NR[$SEQ] + REQUIRED_FRAMES; i++)); do
        FILE=$(printf "${UNCOMPRESSED_DATA_PATHs[$SEQ]}" $i)
        if [[ ! -f "$FILE" ]]; then
            echo "❌ Failed to validate $SEQ due to missing file: $FILE"
            exit 1
		fi
    done
    echo "✅ Validated ${REQUIRED_FRAMES} frames of $SEQ"
done

# ==================================================================================================
# Create output directories and copy binaries
# ==================================================================================================

CURTIME="$(date "+%y-%m-%d-%H%M%S")"
OUT="$BASE_OUTPUT/$JOBNAME-$CURTIME-$JOBNAMECASE"
BATCH_IMPORTANCE="$OUT/jobs/batch_importance"
BATCH_ENCODER="$OUT/jobs/batch_encoder"
BATCH_DECODER="$OUT/jobs/batch_decoder"
BATCH_METRIC="$OUT/jobs/batch_metric"

MKDIRCK() { [[ -d "$1" ]] || mkdir -p "$1"; }

MKDIRCK "$BATCH_ENCODER"
MKDIRCK "$BATCH_DECODER"
MKDIRCK "$BATCH_METRIC"
MKDIRCK "$OUT/bin"
MKDIRCK "$OUT/jobs/done/encoder"
MKDIRCK "$OUT/jobs/done/decoder"
MKDIRCK "$OUT/jobs/done/metric"
MKDIRCK "$OUT/metrics"

CALCULATE_IMPORTANCE_SCORES=1
IMPORTANCE_SCORES_DIR=""        # m75039: path to directory of importance score files for each sequence. If string is empty, files are recomputed
IMPORTANCE_DS_FACTOR=2.0        # m77910: resolution downscaling factor for importance score calculation. Set to 1.0 to disable
IMPORTANCE_MIN_WIDTH=1920       # m77910: guaranteed minimum image width if resolution is downscaled.
if [ $CALCULATE_IMPORTANCE_SCORES == 1 ]; then
    MKDIRCK "$BATCH_IMPORTANCE"
    MKDIRCK "$OUT/jobs/done/importance"
fi

cp "$TMC_ENC_BIN" "$OUT/bin/$(basename $TMC_ENC_BIN)"
if [ $TMC_ENC_BIN != $TMC_DEC_BIN ]; then
    cp "$TMC_DEC_BIN" "$OUT/bin/$(basename $TMC_DEC_BIN)"
fi

TMC_ENC_BIN="$OUT/bin/$(basename $TMC_ENC_BIN)"
TMC_DEC_BIN="$OUT/bin/$(basename $TMC_DEC_BIN)"

cp "$CAMERAPOS_BIN" "$OUT/bin/$(basename $CAMERAPOS_BIN)"
CAMERAPOS_BIN="$OUT/bin/$(basename $CAMERAPOS_BIN)"

if [ -f "$IMP_BIN" ]; then
    cp "$IMP_BIN" "$OUT/bin/$(basename $IMP_BIN)"
    IMP_BIN="$OUT/bin/$(basename $IMP_BIN)"
fi

cd "$OUT/jobs"
RUN_IMPORTANCE="$OUT/jobs/step1_run_importance.sh"
RUN_ENCODER="$OUT/jobs/step2_run_encoder.sh"
RUN_DECODER="$OUT/jobs/step3_run_decoder.sh"
RUN_METRIC="$OUT/jobs/step4_run_metric.sh"
RUN_SUMMARY="$OUT/jobs/step5_run_summary.sh"

# ==================================================================================================
# Generate the scripts
# ==================================================================================================

: > "$RUN_IMPORTANCE"
: > "$RUN_ENCODER"
: > "$RUN_DECODER"
: > "$RUN_METRIC"
: > "$RUN_SUMMARY"

csv_file="$OUT/metrics/$JOBNAME.csv"

echo "$PYTHON $PARSER_SCRIPT --print-header-row > \"$csv_file\"" >> "$RUN_SUMMARY"

for SEQ in "${SEQUENCES[@]}"; do
    if [ "${ENABLE_SEQs[$SEQ]}" -ne 1 ]; then
        echo "⏭️ Skipping disabled $SEQ"
        continue
    fi
    REN_W=$(echo ${RESOLUTIONS[$SEQ]} | cut -d'x' -f1)
    REN_H=$(echo ${RESOLUTIONS[$SEQ]} | cut -d'x' -f2)
    METRIC_CAMERA_DIR="${COLMAP_DIRs[$SEQ]}"
    if [ $USE_JITTERED_METRIC_CAMERAS -eq 1 ]; then
        METRIC_CAMERA_DIR="${JITTER_COLMAP_DIRs[$SEQ]}"
    fi

    for LENGTH in "${LENGTHS[@]}"; do
        case $LENGTH in
            "1F") FRAME_COUNT=1 ; METRIC_CPU=1 ;;
            "NF") FRAME_COUNT=32 ; METRIC_CPU=1 ;;
            *) echo "Unknown length variant: $LENGTH"; exit 1 ;;
        esac
        if [ "${AVAILABLE_FRAMES[$SEQ]}" -lt "$FRAME_COUNT" ]; then
            continue  # Not enough available frames
		fi
        echo
        echo "Processing sequence $LENGTH $SEQ"
        echo "Printing the md5sum of the first input file:"
        md5sum $(printf ${UNCOMPRESSED_DATA_PATHs[$SEQ]} ${START_FRAME_NR[$SEQ]})
        
        if [ $CALCULATE_IMPORTANCE_SCORES == 1 ]; then
            SEQ_GROUP_DIR="$OUT/results/$LENGTH/$SEQ/importance_scores"
            MKDIRCK "$SEQ_GROUP_DIR"
            
			# Calculate Slurm array bounds based on frames
			START_ID=${START_FRAME_NR[$SEQ]}
			END_ID=$(( START_ID + FRAME_COUNT - 1 ))
			
			JOBFILE="$BATCH_IMPORTANCE/$JOBNAME-$CURTIME-$LENGTH-$SEQ-ARRAY.sh"
			{
				echo "#!/bin/bash"
				echo "#SBATCH -J ${SEQ}-IMPORTANCE-ARRAY"
				# We handle logs manually inside the script execution line to preserve exact file naming conventions!
				echo "#SBATCH --output=/dev/null"
				echo "#SBATCH --error=/dev/null"
				echo "#SBATCH -p ngc" 
				echo "#SBATCH -N 1" 
				echo "#SBATCH --cpus-per-task=${METRICS_THREADS}" 
				echo "#SBATCH --mem-per-cpu=2G"
				# CRITICAL: Limit concurrent storage access. Only allow 4 frames to copy/compute at once
				echo "#SBATCH --array=${START_ID}-${END_ID}%4"
				echo "set -euo pipefail"
				echo ""
				echo "# Format task ID into 4-digit zero-padded string matching your template"
				echo 'FRAME_NR=$(printf "%04i" $SLURM_ARRAY_TASK_ID)'
				echo 'FRAME="frame_${FRAME_NR}"'
				echo "INPUT_FILE=\$(printf \"${UNCOMPRESSED_DATA_PATHs[$SEQ]}\" \$SLURM_ARRAY_TASK_ID)"
				echo "LOGFILE=\"$SEQ_GROUP_DIR/${LENGTH}_${SEQ}_\${FRAME_NR}.importance.log\""
				echo "ERRFILE=\"$SEQ_GROUP_DIR/${LENGTH}_${SEQ}_\${FRAME_NR}.importance.err\""
				echo ""
				echo "exec > \"\$LOGFILE\" 2> \"\$ERRFILE\""
				echo ""
				echo "RESULT_LOCAL_DIR=\"/tmp/${JOBNAME}-${CURTIME}-${LENGTH}-${SEQ}-\${FRAME_NR}-VPCC-IMP\"" 
				echo "mkdir -p \$RESULT_LOCAL_DIR"
				echo "rsync -aHAXx --inplace --numeric-ids \"\$INPUT_FILE\" \"\$RESULT_LOCAL_DIR/\${FRAME}.ply\""
				echo "rsync -aHAXx --inplace --numeric-ids \"${COLMAP_DIRs[$SEQ]}/\${FRAME}/sparse/images.bin\" \"\$RESULT_LOCAL_DIR/.\""
				echo "rsync -aHAXx --inplace --numeric-ids \"${COLMAP_DIRs[$SEQ]}/\${FRAME}/sparse/cameras.bin\" \"\$RESULT_LOCAL_DIR/.\""
				echo ""
				echo "$CAMERAPOS_BIN camera --input=\"\$RESULT_LOCAL_DIR/\${FRAME}.ply\" --output=\"\$RESULT_LOCAL_DIR/\$FRAME.camerpos.ply\" --image=\"\$RESULT_LOCAL_DIR/images.bin\" --camera=\"\$RESULT_LOCAL_DIR/cameras.bin\"" 
				echo ""
				echo "$TIME $IMP_BIN --threads=$METRICS_THREADS -a \"\$RESULT_LOCAL_DIR/\$FRAME.camerpos.ply\" --impScore=\"\$RESULT_LOCAL_DIR/\$FRAME.impScores.txt\" --downscaleFactor=$IMPORTANCE_DS_FACTOR --downscaleMinWidth=$IMPORTANCE_MIN_WIDTH" 
				echo ""
				#echo "rsync -aHAXx --inplace --numeric-ids \"\$RESULT_LOCAL_DIR/\$FRAME.camerpos.ply\" \"$SEQ_GROUP_DIR/\$FRAME.camerpos.ply\""
				echo "rsync -aHAXx --inplace --numeric-ids \"\$RESULT_LOCAL_DIR/\$FRAME.impScores.txt\" \"$SEQ_GROUP_DIR/\$FRAME.impScores.txt\""
				echo "rm -Rf \"\$RESULT_LOCAL_DIR\""
				echo "touch $OUT/jobs/done/importance/\${SLURM_ARRAY_JOB_ID}_\${SLURM_ARRAY_TASK_ID}"
			} > "$JOBFILE"
			chmod +x "$JOBFILE"
			echo "sbatch $JOBFILE" >> "$RUN_IMPORTANCE"
		else
            SEQ_GROUP_DIR="$IMPORTANCE_SCORES_DIR/$LENGTH/$SEQ"
        fi

        echo "Configuration path: ${CFG_PATH}"
        CFG_RATE_DIRs=($CFG_PATH/hm-main10/rate/*)
    
	    for CFG_RATE_DIR in "${CFG_RATE_DIRs[@]}"; do
			RATE="$(basename "$CFG_RATE_DIR")"

            if [ "$RATE" = "lossless" ] && [[ ! " ${CODINGS[@]} " =~ "CW" ]]; then
                echo Condition CW is disabled
                continue
            fi
            if [ "$RATE" != "lossless" ] && [[ ! " ${CODINGS[@]} " =~ "C2" ]]; then
                echo Condition C2 is disabled
                continue
            fi

			RESULT_DIR="$OUT/results/$LENGTH/$SEQ/$RATE"
            MKDIRCK "$RESULT_DIR/plys"
            MKDIRCK "$RESULT_DIR/pos_plys"
            MKDIRCK "$RESULT_DIR/metrics"
            if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
                MKDIRCK "$RESULT_DIR/debug"
            fi

			echo "Rate point: $SEQ/$RATE"

			RESULT_LOCAL_DIR=~/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE-VPCC-ENC
            LOGFILE="$RESULT_DIR/${LENGTH}_${SEQ}_${RATE}.encoder.log"
            ERRFILE="$RESULT_DIR/${LENGTH}_${SEQ}_${RATE}.encoder.err"
			JOBFILE="$BATCH_ENCODER/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE.sh"
			{
				echo "#!/bin/bash"
				echo "#SBATCH -J ${SEQ}-${RATE}-VPCC-ENC"
				echo "#SBATCH --output=$LOGFILE"
				echo "#SBATCH -e $ERRFILE"
				echo "#SBATCH -p ngc # Partition" 
				echo "#SBATCH -n 1 # one core" 
				echo "#SBATCH -N 1 # on one node" 
				echo "#SBATCH --mem ${MEMORY_VPCC[$SEQ]} # Memory request of ${MEMORY_VPCC[$SEQ]}"
				echo ""
				echo "hostname"
				echo "# creating local directory"
				echo "mkdir -p \"$RESULT_LOCAL_DIR\""
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
					echo "mkdir -p \"$RESULT_LOCAL_DIR/debug\""
                fi
				echo ""
				echo "# Encode all $FRAME_COUNT frames in one invocation"
				echo "$TIME $TMC_ENC_BIN \\"
				echo "    --uncompressedDataPath=${UNCOMPRESSED_DATA_PATHs[$SEQ]} \\"
				echo "    --configurationFolder=$CFG_PATH/ \\"
				echo "    --config=$CFG_PATH/gs-ctc-anchor.cfg \\"\
				#echo "    --config=$CFG_PATH/gs-ctc-opacity-piecewise.cfg \\"\
				echo "    --config=$CFG_RATE_DIR \\"
                echo "    --importanceScoresPath=\"$SEQ_GROUP_DIR/frame_%04i.impScores.txt\" \\"
				echo "    --startFrameNumber=${START_FRAME_NR[$SEQ]} \\"
				echo "    --frameCount=$FRAME_COUNT \\"
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
                    echo "    --keepIntermediateFiles=1 --debugPath=$RESULT_LOCAL_DIR/debug \\"
                fi
				echo "    --compressedStreamPath=$RESULT_LOCAL_DIR/${LENGTH}_${SEQ}_${RATE}.bin \\"
                echo ""
                if [ "$V3C_PARSER_CHECK" -eq 1 ]; then
                    echo "# Try to parse the bitstream with the V3C parser"
                    echo "$V3C_PARSER_BIN $RESULT_LOCAL_DIR/${LENGTH}_${SEQ}_${RATE}.bin > $RESULT_LOCAL_DIR/${LENGTH}_${SEQ}_${RATE}.hls || true"
                fi
				echo "# copy results back to the storage and delete local folder"
				echo "rsync -aHAXx --inplace --numeric-ids $RESULT_LOCAL_DIR/* $RESULT_DIR/."
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
                    echo "rsync -aHAXx --inplace --numeric-ids $RESULT_LOCAL_DIR/debug/* $RESULT_DIR/debug/."
                fi
				echo "rm -Rf \"$RESULT_LOCAL_DIR\""
                echo ""
                echo "touch $OUT/jobs/done/encoder/\$SLURM_JOB_ID"
            } > "$JOBFILE"
            chmod +x "$JOBFILE"
            echo "$JOBFILE > $LOGFILE 2> $ERRFILE" >> "$RUN_ENCODER"

			RESULT_LOCAL_DIR=~/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE-VPCC-DEC
            LOGFILE="$RESULT_DIR/${LENGTH}_${SEQ}_${RATE}.decoder.log"
            ERRFILE="$RESULT_DIR/${LENGTH}_${SEQ}_${RATE}.decoder.err"
            JOBFILE="$BATCH_DECODER/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE.sh"
            {
				echo "#!/bin/bash"
				echo "#SBATCH -J ${SEQ}-${RATE}-VPCC-DEC"
				echo "#SBATCH --output=$LOGFILE"
				echo "#SBATCH -e $ERRFILE"
				echo "#SBATCH -p ngc # Partition" 
				echo "#SBATCH -n 1 # one core" 
				echo "#SBATCH -N 1 # on one node" 
				echo "#SBATCH --mem ${MEMORY_VPCC[$SEQ]} # Memory request of ${MEMORY_VPCC[$SEQ]}"
				echo ""
				echo "hostname"
				echo "# creating local directory"
				echo "mkdir -p \"$RESULT_LOCAL_DIR\""
				echo "mkdir -p \"$RESULT_LOCAL_DIR/plys\""
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
					echo "mkdir -p \"$RESULT_LOCAL_DIR/debug\""
                fi
				echo ""
				echo "# copying the binary"
				echo "rsync -aHAXx --inplace --numeric-ids $RESULT_DIR/*.bin $RESULT_LOCAL_DIR/."
                if [ $CONFORMANCE -eq 1 ]; then
					echo "rsync -aHAXx --inplace --numeric-ids $RESULT_DIR/*enc*.txt $RESULT_LOCAL_DIR/."
                fi
				echo ""
				echo "# Decode all frames from single bitstream"
				echo "$TIME $TMC_DEC_BIN \\"
				echo "    --compressedStreamPath=$RESULT_LOCAL_DIR/${LENGTH}_${SEQ}_${RATE}.bin \\"
				echo "    --reconstructedDataPath=$RESULT_LOCAL_DIR/plys/${LENGTH}_${SEQ}_${RATE}_%04i.decoded.ply \\"
				echo "    --computeMetrics=0 --computeChecksum=0 \\"
                if [ $CONFORMANCE -eq 1 ]; then
					echo "    --checkConformance=1 --path=$RESULT_LOCAL_DIR/${LENGTH}_${SEQ}_${RATE}_ \\"
                fi
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
                    echo "    --keepIntermediateFiles=1 --debugPath=$RESULT_LOCAL_DIR/debug \\"                    
                fi
				echo "    --startFrameNumber=${START_FRAME_NR[$SEQ]}"
                if [ $LOD_TARGET_DECODER != "0" ]; then
                    echo "    --lodTargetLodMask=$LOD_TARGET_DECODER \\"
                fi
                echo ""
				echo "# copy results back to the storage and delete local folder"
				echo "rm $RESULT_LOCAL_DIR/*.bin"
				echo "rsync -aHAXx --inplace --numeric-ids $RESULT_LOCAL_DIR/* $RESULT_DIR/."
				echo "rsync -aHAXx --inplace --numeric-ids $RESULT_LOCAL_DIR/plys/* $RESULT_DIR/plys/."
                if [ $KEEP_INTERMEDIATE_FILES -eq 1 ]; then
                    echo "rsync -aHAXx --inplace --numeric-ids $RESULT_LOCAL_DIR/debug/* $RESULT_DIR/debug/."
                fi
				echo "rm -Rf \"$RESULT_LOCAL_DIR\""
				echo ""
				echo "touch $OUT/jobs/done/decoder/\$SLURM_JOB_ID"
			} > "$JOBFILE"
			chmod +x "$JOBFILE"
            echo "$JOBFILE > $LOGFILE 2> $ERRFILE" >> "$RUN_DECODER"

			# Replace your inner Metric frame creation loop with this single Array definition:
			START_ID=${START_FRAME_NR[$SEQ]}
			END_ID=$(( START_ID + FRAME_COUNT - 1 ))

			JOBFILE="$BATCH_METRIC/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE-METRIC-ARRAY.sh"
			{
				echo "#!/bin/bash"
				echo "#SBATCH -J $SEQ-$RATE-METRIC-ARRAY"
				echo "#SBATCH --output=/dev/null"
				echo "#SBATCH --error=/dev/null"
				echo "#SBATCH -p metric" 
				echo "#SBATCH -N 1" 
				echo "#SBATCH --cpus-per-task=${METRICS_THREADS}" 
				echo "#SBATCH --mem=${MEMORY_MMETRIC[$SEQ]}"
				# Choke the storage network bandwidth: limit to 4 parallel metric jobs at once
				echo "#SBATCH --array=${START_ID}-${END_ID}%4"
				echo "set -euo pipefail"
				echo ""
				echo 'FRAME_NR=$(printf "%04i" $SLURM_ARRAY_TASK_ID)'
				echo 'FRAME="frame_${FRAME_NR}"'
				echo "INPUT_FILE=\$(printf \"${UNCOMPRESSED_DATA_PATHs[$SEQ]}\" \$SLURM_ARRAY_TASK_ID)"
				echo "LOGFILE=\"$RESULT_DIR/metrics/${LENGTH}_${SEQ}_${RATE}_\${FRAME_NR}.metric.log\""
				echo "ERRFILE=\"$RESULT_DIR/metrics/${LENGTH}_${SEQ}_${RATE}_\${FRAME_NR}.metric.err\""
				echo ""
				echo "exec > \"\$LOGFILE\" 2> \"\$ERRFILE\""
				echo ""
				echo "RESULT_LOCAL_DIR=/tmp/$JOBNAME-$CURTIME-$LENGTH-$SEQ-$RATE-\${FRAME_NR}-METRIC"
				echo "mkdir -p \"\$RESULT_LOCAL_DIR/plys\" \"\$RESULT_LOCAL_DIR/pos_plys\" \"\$RESULT_LOCAL_DIR/metrics\""
				echo "rsync -aHAXx --inplace --numeric-ids $RESULT_DIR/plys/${LENGTH}_${SEQ}_${RATE}_\${FRAME_NR}.decoded.ply \$RESULT_LOCAL_DIR/plys/."
				echo ""
				echo "$CAMERAPOS_BIN camera --input=\"\$INPUT_FILE\" --output=\"\$RESULT_LOCAL_DIR/pos_plys/\$FRAME.camerpos.ply\" --image=\"$METRIC_CAMERA_DIR/\$FRAME/sparse/$METRIC_IMAGE_FILE\" --camera=\"$METRIC_CAMERA_DIR/\$FRAME/sparse/$METRIC_CAMERA_FILE\""
				echo ""
				echo "$TIME $METRIC -v 1 --startFrame=0 --frameCount=1 --cpu=$METRIC_CPU --useCameraPosition=1 --threads=$METRICS_THREADS --width=$REN_W --height=$REN_H --source=\"\$RESULT_LOCAL_DIR/pos_plys/\$FRAME.camerpos.ply\" --decode=\"\$RESULT_LOCAL_DIR/plys/${LENGTH}_${SEQ}_${RATE}_\${FRAME_NR}.decoded.ply\" --output=\"\$RESULT_LOCAL_DIR/metrics/${LENGTH}_${SEQ}_${RATE}_\${FRAME_NR}.decoded.ply.metric\""
				echo ""
				echo "rsync -aHAXx --inplace --numeric-ids \$RESULT_LOCAL_DIR/metrics/* $RESULT_DIR/metrics/."
				echo "rm -Rf \$RESULT_LOCAL_DIR"
				echo "touch $OUT/jobs/done/metric/\${SLURM_ARRAY_JOB_ID}_\${SLURM_ARRAY_TASK_ID}"
			} > "$JOBFILE"
			chmod +x "$JOBFILE"
			echo "$PYTHON $PARSER_SCRIPT -d \"$RESULT_DIR\" -l \"$LENGTH\" -s \"$SEQ\" -r \"$RATE\" -f ${START_FRAME_NR[$SEQ]} -n $FRAME_COUNT >> \"$csv_file\"" >> "$RUN_SUMMARY"
		done
        echo
	done
done

echo "$PYTHON $SCRIPT_DIR/gsc_csv2excel.py -t \"$SCRIPT_DIR/templates/WG7N1646_template.xlsm\" -a \"$SCRIPT_DIR/anchor_results/VPCC-GS.csv\" -p \"$csv_file\" -x \"$OUT/metrics/VPCC-GS-Anchor__vs__$JOBNAMECASE.xlsm\"" >> "$RUN_SUMMARY"

# ==================================================================================================
# Functions for parallel jobs
# ==================================================================================================

run_with_progress() {
    local jobfile="$1"
    local max_parallel="$2"
    local total
    total=$(wc -l < "$jobfile")
    local count=0
    # Default to nproc if not provided or invalid
    if [[ -z "$max_parallel" || "$max_parallel" -lt 1 ]]; then
        max_parallel=$(nproc)
    fi

    echo "Total jobs: $total"
    cat "$jobfile" | xargs -P "${max_parallel}" -I {} bash -c '{} ; echo DONE' |
    while read -r signal; do
        count=$((count+1))
        percent=$((count*100/total))
        echo -ne "Progress: $count/$total (${percent}%)\r"
    done
    echo
}

run_with_progress_sbatch_with_importance_wait() {
    local importance_dir="$1"
    local enc_dir="$2"
    local dec_dir="$3"
    local metric_dir="$4"
    local done_dir="$5"
    mkdir -p "$done_dir/importance" "$done_dir/encoder" "$done_dir/decoder" "$done_dir/metric"

    local total_importance_tasks=0
    local total_encoder_tasks=0
    local total_decoder_tasks=0
    local total_metric_tasks=0
    declare -A importance_job_ids

    echo "=== STEP 1: SUBMITTING IMPORTANCE ARRAYS ==="
    for file in $(ls -1 "$importance_dir" 2>/dev/null); do
        local array_line=$(grep "#SBATCH --array=" "$importance_dir/$file" || true)
        local frame_count=1
        if [[ -n "$array_line" ]]; then
            local range=$(echo "$array_line" | cut -d'=' -f2 | cut -d'%' -f1)
            local start_f=$(echo "$range" | cut -d'-' -f1)
            local end_f=$(echo "$range" | cut -d'-' -f2)
            frame_count=$(( end_f - start_f + 1 ))
        fi
        total_importance_tasks=$(( total_importance_tasks + frame_count ))
        local imp_id=$(sbatch "$importance_dir/$file" | awk '{print $4}')
        local root="${file%-ARRAY.sh}"
        importance_job_ids[$root]="$imp_id"
        sleep 0.1
    done

    echo "=== STEPS 2, 3, 4: SUBMITTING DEPENDENT PIPELINES ==="
    for file_enc in $(ls -1 "$enc_dir" 2>/dev/null); do
        total_encoder_tasks=$(( total_encoder_tasks + 1 ))
        total_decoder_tasks=$(( total_decoder_tasks + 1 ))
        local name="${file_enc%.*}"
        local enc_root="${name%-*}"

        local dep_arg=""
        if [[ -n "${importance_job_ids[$enc_root]+_}" ]]; then
            dep_arg="--dependency=afterok:${importance_job_ids[$enc_root]}"
        fi

        # Encoder submission
        local encid=$(sbatch $dep_arg "$enc_dir/$file_enc" | awk '{print $4}')
        sleep 0.1

        # Decoder submission
        local file_dec="$dec_dir/${name}.sh"
        local decid=$(sbatch --dependency=afterok:$encid "$file_dec" | awk '{print $4}')
        sleep 0.1

        # Metric Array submission
        local file_metric="$metric_dir/${name}-METRIC-ARRAY.sh"
        if [[ -f "$file_metric" ]]; then
            local m_array_line=$(grep "#SBATCH --array=" "$file_metric" || true)
            local m_frame_count=1
            if [[ -n "$m_array_line" ]]; then
                local m_range=$(echo "$m_array_line" | cut -d'=' -f2 | cut -d'%' -f1)
                local m_start_f=$(echo "$m_range" | cut -d'-' -f1)
                local m_end_f=$(echo "$m_range" | cut -d'-' -f2)
                m_frame_count=$(( m_end_f - m_start_f + 1 ))
            fi
            total_metric_tasks=$(( total_metric_tasks + m_frame_count ))
            sbatch --dependency=afterok:$decid "$file_metric" > /dev/null
            sleep 0.1
        fi
    done

    local total_all_tasks=$(( total_importance_tasks + total_encoder_tasks + total_decoder_tasks + total_metric_tasks ))
    echo "All scripts submitted to Slurm master queues safely."
    sleep 2

    while true; do
        local done_importance=$(ls -1 "$done_dir/importance" 2>/dev/null | wc -l)
        local done_encoder=$(ls -1 "$done_dir/encoder" 2>/dev/null | wc -l)
        local done_decoder=$(ls -1 "$done_dir/decoder" 2>/dev/null | wc -l)
        local done_metric=$(ls -1 "$done_dir/metric" 2>/dev/null | wc -l)
        local total_done=$(( done_importance + done_encoder + done_decoder + done_metric ))
        
        local percent=0
        if (( total_all_tasks > 0 )); then percent=$(( total_done * 100 / total_all_tasks )); fi
        echo -ne "Progress: ${total_done}/${total_all_tasks} (${percent}%) | IMP: ${done_importance}/${total_importance_tasks} | ENC: ${done_encoder}/${total_encoder_tasks} | DEC: ${done_decoder}/${total_decoder_tasks} | MET: ${done_metric}/${total_metric_tasks}\r"
        if (( total_done >= total_all_tasks )); then break; fi
        sleep 5
    done
    echo
}

run_with_progress_sbatch_wait() {
    local enc_dir="$1"
    local dec_dir="$2"
    local metric_dir="$3"
    local done_dir="$4"
    mkdir -p "$done_dir"

    local total_encoder_tasks=0
    local total_decoder_tasks=0
    local total_metric_tasks=0

    echo "=== STEPS 2, 3, 4: SUBMITTING DEPENDENT PIPELINES ==="
    for file_enc in $(ls -1 "$enc_dir" 2>/dev/null); do
        total_encoder_tasks=$(( total_encoder_tasks + 1 ))
        total_decoder_tasks=$(( total_decoder_tasks + 1 ))
        local name="${file_enc%.*}"
        local enc_root="${name%-*}"

        # Encoder submission
        local encid=$(sbatch "$enc_dir/$file_enc" | awk '{print $4}')
        sleep 0.1

        # Decoder submission
        local file_dec="$dec_dir/${name}.sh"
        local decid=$(sbatch --dependency=afterok:$encid "$file_dec" | awk '{print $4}')
        sleep 0.1

        # Metric Array submission
        local file_metric="$metric_dir/${name}-METRIC-ARRAY.sh"
        if [[ -f "$file_metric" ]]; then
            local m_array_line=$(grep "#SBATCH --array=" "$file_metric" || true)
            local m_frame_count=1
            if [[ -n "$m_array_line" ]]; then
                local m_range=$(echo "$m_array_line" | cut -d'=' -f2 | cut -d'%' -f1)
                local m_start_f=$(echo "$m_range" | cut -d'-' -f1)
                local m_end_f=$(echo "$m_range" | cut -d'-' -f2)
                m_frame_count=$(( m_end_f - m_start_f + 1 ))
            fi
            total_metric_tasks=$(( total_metric_tasks + m_frame_count ))
            sbatch --dependency=afterok:$decid "$file_metric" > /dev/null
            sleep 0.1
        fi
    done

    local total_all_tasks=$(( total_encoder_tasks + total_decoder_tasks + total_metric_tasks ))
    echo "All scripts submitted to Slurm master queues safely."
    sleep 2

    while true; do
        local done_encoder=$(ls -1 "$done_dir/encoder" 2>/dev/null | wc -l)
        local done_decoder=$(ls -1 "$done_dir/decoder" 2>/dev/null | wc -l)
        local done_metric=$(ls -1 "$done_dir/metric" 2>/dev/null | wc -l)
        local total_done=$(( done_encoder + done_decoder + done_metric ))
        
        local percent=0
        if (( total_all_tasks > 0 )); then percent=$(( total_done * 100 / total_all_tasks )); fi
        echo -ne "Progress: ${total_done}/${total_all_tasks} (${percent}%) | ENC: ${done_encoder}/${total_encoder_tasks} | DEC: ${done_decoder}/${total_decoder_tasks} | MET: ${done_metric}/${total_metric_tasks}\r"
        if (( total_done >= total_all_tasks )); then break; fi
        sleep 5
    done
    echo
}

## Master run scripts
MASTER_RUN_SLURM="$OUT/jobs/run_all_slurm.sh"
MASTER_RUN="$OUT/jobs/run_all.sh"


# SLURM version
{
    echo "#!/bin/bash"
    echo "set -euo pipefail"
    echo
} > "$MASTER_RUN_SLURM"
if [  $CALCULATE_IMPORTANCE_SCORES == 1  ]; then
  declare -f run_with_progress_sbatch_with_importance_wait >> "$MASTER_RUN_SLURM"
else
  declare -f run_with_progress_sbatch_wait >> "$MASTER_RUN_SLURM"
fi
{
    echo "#!/bin/bash"
    echo "set -euo pipefail"
    echo "cd $(dirname "$(readlink -f "$0" 2>/dev/null || realpath "$0")")"
    echo
    echo "echo '🔧 Detected nproc = $(nproc)'"
    echo
    if [ $CALCULATE_IMPORTANCE_SCORES == 1 ]; then
        echo "echo '▶ Step 1/2/3/4: importance score, VPCC encode/decode and Metric computation in parallel'"
        echo "run_with_progress_sbatch_with_importance_wait \"$BATCH_IMPORTANCE\" \"$BATCH_ENCODER/\" \"$BATCH_DECODER/\" \"$BATCH_METRIC/\" \"$OUT/jobs/done/\""
        echo
    else
	    echo "echo '▶ Step 2/3/4: VPCC encode/decode and Metric in parallel'"
	    echo "run_with_progress_sbatch_wait \"$BATCH_ENCODER/\" \"$BATCH_DECODER/\" \"$BATCH_METRIC/\" \"$OUT/jobs/done/\" "
    fi
    echo
    echo "echo '▶ Step 5: Summary generation'"
    echo "bash \"$RUN_SUMMARY\""
    echo "echo '✅ All tasks completed'"
} >> "$MASTER_RUN_SLURM"
chmod +x "$MASTER_RUN_SLURM"

# Local version
{
    echo "#!/bin/bash"
    echo "set -euo pipefail"
    echo
} > "$MASTER_RUN"
declare -f run_with_progress >> "$MASTER_RUN"
{
    echo
    echo "cd $(dirname "$(readlink -f "$0" 2>/dev/null || realpath "$0")")"
    echo
    echo "echo '🔧 Detected nproc = $(nproc)'"
    echo
    if [ $CALCULATE_IMPORTANCE_SCORES == 1 ]; then
        echo "echo '▶ Step 1: IMPORTANCE_SCORES_DIR not set -> importance score calculation in parallel'"
        echo "run_with_progress \"$RUN_IMPORTANCE\"" 1
        echo
    fi
    echo "echo '▶ Step 2: VPCC encode/decode in parallel'"
    echo "run_with_progress \"$RUN_ENCODER\" \$(nproc)"
    echo
    echo "echo '▶ Step 3: VPCC encode/decode in parallel'"
    echo "run_with_progress \"$RUN_DECODER\" \$(nproc)"
    echo
    echo "echo '▶ Step 4: Metric calculation in parallel'"
    echo "run_with_progress \"$RUN_METRIC\"" 1
    echo
    echo "echo '▶ Step 5: Summary generation'"
    echo "bash \"$RUN_SUMMARY\""
    echo "echo '✅ All tasks completed'"
} >> "$MASTER_RUN"
chmod +x "$MASTER_RUN"

# ==================================================================================================
# Summary
# ==================================================================================================

echo
echo "[Generated scripts]"
if [ $CALCULATE_IMPORTANCE_SCORES == 1 ]; then
    echo "$RUN_IMPORTANCE"
fi
echo "$RUN_ENCODER"
echo "$RUN_DECODER"
echo "$RUN_METRIC"
echo "$RUN_SUMMARY"
echo "$MASTER_RUN"
echo "$MASTER_RUN_SLURM"
echo
echo "[Experiment settings]"
echo "Job name: $JOBNAME"
echo "Auto run: $AUTO_RUN" 
echo "Lengths: ${LENGTHS[*]}"
echo "Codings: ${CODINGS[*]}"
echo "Keep intermediate files: $KEEP_INTERMEDIATE_FILES"
echo "Generate PNGs: $GENERATE_PNGs"
echo "Experiment mode: $EXPERIMENT_MODE"
echo
echo "💡 Run (Local): bash \"$MASTER_RUN\""
echo "💡 Run (Slurm): bash \"$MASTER_RUN_SLURM\""

# ==================================================================================================
# Auto run (if enabled)
# ==================================================================================================

if [ $AUTO_RUN == 1 ]; then
    bash "$MASTER_RUN"
elif [ $AUTO_RUN == 2 ]; then
    bash "$MASTER_RUN_SLURM"
fi
