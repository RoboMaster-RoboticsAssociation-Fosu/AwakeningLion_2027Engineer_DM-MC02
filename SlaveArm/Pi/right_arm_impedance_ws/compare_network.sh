# DDS remains on each host's loopback. The display bridge carries operator data over TCP.
compare_network() {
    export ARM_DISPLAY_HOST="$1"
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    local prefix config
    local -a prefixes
    IFS=: read -ra prefixes <<< "$AMENT_PREFIX_PATH"
    for prefix in "${prefixes[@]}"; do
        config="$prefix/share/arm_v2_cat_vr/config/local_cyclonedds.xml"
        if [[ -r "$config" ]]; then
            export CYCLONEDDS_URI="file://$config"
            return 0
        fi
    done
    echo '找不到单臂 ROS 的本地 DDS 配置' >&2
    return 1
}
