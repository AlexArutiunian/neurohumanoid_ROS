# Source in each terminal, from any working directory.
_soarm_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$_soarm_root/install/setup.bash"
export SOARM_LOCAL="$_soarm_root/local"
export SOARM_BRINGUP="$SOARM_LOCAL/bringup.json"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}" ROS_LOCALHOST_ONLY=1
unset _soarm_root
