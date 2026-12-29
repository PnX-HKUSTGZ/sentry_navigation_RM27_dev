# Source from simulation/sim and tools/nav before loading ROS overlays.
rev=$(cat "$root/simulation/revision")
[[ "$rev" =~ ^[0-9a-f]{40}$ ]] || exit 1
export RM27_SIM_VERSION=${RM27_SIM_VERSION:-v2}
case "$RM27_SIM_VERSION" in
    original) cache="$root/.sim/$rev"; source_tree=reference ;;
    v2) cache="$root/.sim/$rev-v2"; source_tree=patched ;;
    *) echo "RM27_SIM_VERSION must be original or v2" >&2; exit 2 ;;
esac
export RM27_SIM_ID=${cache##*/}
export RM27_SIM_PREFIX="$cache/install"
export RM27_BASE="$cache/$source_tree/src/pnx-launch/launch_bringup"

# Set the profile before any participant is created, including test readers.
rm27_configure_transport() {
    if [[ "$RM27_SIM_VERSION" == v2 ]]; then
        local profile="$RM27_SIM_PREFIX/rm_27_stimulation/share/rm_27_stimulation/config/fastdds_large_clouds.xml"
        profile=${FASTDDS_DEFAULT_PROFILES_FILE:-${FASTRTPS_DEFAULT_PROFILES_FILE:-$profile}}
        export FASTDDS_DEFAULT_PROFILES_FILE="$profile" FASTRTPS_DEFAULT_PROFILES_FILE="$profile"
    fi
}
