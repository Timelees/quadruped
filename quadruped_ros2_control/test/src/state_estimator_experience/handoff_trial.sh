#!/bin/bash
# Source ROS 2 and install/setup.bash. Run from the workspace root.
set -eu
T=$(dirname "$0")
trial=$1
seed=$2
case "$3" in
    dynamic|capture|rear) walk=false; capture=true ;;
    walk) walk=true; capture=false ;;
    default) walk=false; capture=false ;;
    *) echo "Expected default, capture, dynamic, rear or walk" >&2; exit 2 ;;
esac
case "$4" in
    low) speed=.3; duration=53 ;;
    medium) speed=.6; duration=42 ;;
    high) speed=1; duration=39 ;;
    *) echo "Expected low, medium or high" >&2; exit 2 ;;
esac
root=$PWD/results/handoff$trial
mkdir -p results
mkdir "$root"
cp -a install/cyberdog_description/share "$root/"
y=$root/share/cyberdog_description/config/gazebo.yaml
dynamic=false
if [[ $3 == dynamic ]]; then dynamic=true; fi
sed -E -e "s/(stair_dynamic_support: )(true|false)/\1$dynamic/" \
       -e "s/(stair_single_swing: )(true|false)/\1$walk/" \
       -e "s/(stair_capture_(step|timing): )(true|false)/\1$capture/" "$y" > "$y.new"
mv "$y.new" "$y"
echo "$3" > "$root/variant"
if [[ $3 == rear ]]; then
    ref=$(dirname "$y")/ocs2/reference.info
    sed -E '/R[LR]_thigh_joint/s/0\.72/0.84/' "$ref" > "$ref.new"
    mv "$ref.new" "$ref"
fi
export AMENT_PREFIX_PATH=$root:$AMENT_PREFIX_PATH ROS_DOMAIN_ID=$((50+trial%40))
python3 -B "$T/stairs.py" "$root/data" --seed "$seed" --speed "$speed" --duration "$duration" > "$root/progress.log" 2>&1
python3 -B "$T/course_report.py" "$root/data" > "$root/report.log"
python3 -B "$T/handoff_report.py" "$root/data"
