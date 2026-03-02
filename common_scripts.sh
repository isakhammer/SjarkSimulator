
source /root/code/install/setup.bash

alias so='source /root/.bashrc'
alias cbs='colcon build --symlink-install'
# alias cb='colcon build'
pyfast() {
  cd /root/code/src/sj_utils && pytest test
}

# TODO: Add a separate alias to run pytest across all ROS 2 packages.
alias bo='sudo bash build_overview_docker.sh'
alias clean_ws='cd /root/code/ && rm -rf build install log src/*/build src/*/install src/*/log'

ensure_numpy_headers() {
  if [[ -d /usr/include/numpy ]]; then
    return 0
  fi
  for candidate in \
    /usr/local/lib/python3.10/dist-packages/numpy/_core/include/numpy \
    /usr/local/lib/python3.10/dist-packages/numpy/core/include/numpy \
    /usr/lib/python3/dist-packages/numpy/core/include/numpy; do
    if [[ -d "${candidate}" ]]; then
      ln -s "${candidate}" /usr/include/numpy
      return 0
    fi
  done
  echo "warning: numpy headers not found; rosidl python generation may fail" >&2
  return 1
}

cb() {
  ensure_numpy_headers
  cd /root/code/ && colcon build --symlink-install && source /root/.bashrc
}

cbb() {
  ensure_numpy_headers
  cd /root/code/ && colcon build --symlink-install && pyfast && source /root/.bashrc
}

cbbb() {
  ensure_numpy_headers
  cd /root/code/ && rm -rf build install log src/*/build src/*/install src/*/log && colcon build --symlink-install && pyfast && source /root/.bashrc
}

ct() {
  ensure_numpy_headers
  cd /root/code/
  colcon build --symlink-install
  colcon test
  colcon test-result --verbose
}


alias colc='colcon build --packages-select cpp_pubsub'
alias install_setup='. install/setup.bash' # do research when to do this.

alias lc='ros2 launch sj_launch controller_launch.py'

lsc () {
  local path_type=""
  local rviz="false"
  local plotjuggler="false"
  local config=""
  for arg in "$@"; do
    case "$arg" in
      --PATH=*)
        path_type="${arg#--PATH=}"
        ;;
      --CONFIG=*)
        config="${arg#--CONFIG=}"
        ;;
      --RVIZ|--rviz)
        rviz="true"
        ;;
      --NO-RVIZ|--no-rviz)
        rviz="false"
        ;;
      --PLOTJUGGLER|--plotjuggler)
        plotjuggler="true"
        ;;
      --NO-PLOTJUGGLER|--no-plotjuggler)
        plotjuggler="false"
        ;;
    esac
  done
  local cfg_arg=()
  if [ -n "$config" ]; then
    cfg_arg=("config:=$config")
  fi
  if [ -n "$path_type" ]; then
    ros2 launch sj_launch sim_controller_6dof_launch.py "${cfg_arg[@]}" path_type:="$path_type" rviz:="$rviz" plotjuggler:="$plotjuggler"
  else
    ros2 launch sj_launch sim_controller_6dof_launch.py "${cfg_arg[@]}" rviz:="$rviz" plotjuggler:="$plotjuggler"
  fi
}

lsc6 () {
  local path_type="CHALLENGE"
  local rviz="false"
  local plotjuggler="false"
  local config=""
  local duration="20"
  for arg in "$@"; do
    case "$arg" in
      --PATH=*)
        path_type="${arg#--PATH=}"
        ;;
      --CONFIG=*)
        config="${arg#--CONFIG=}"
        ;;
      --RVIZ|--rviz)
        rviz="true"
        ;;
      --NO-RVIZ|--no-rviz)
        rviz="false"
        ;;
      --PLOTJUGGLER|--plotjuggler)
        plotjuggler="true"
        ;;
      --NO-PLOTJUGGLER|--no-plotjuggler)
        plotjuggler="false"
        ;;
      duration=*|--duration=*|--DURATION=*)
        duration="${arg#*=}"
        ;;
    esac
  done
  local cfg_arg=()
  if [ -n "$config" ]; then
    cfg_arg=("config:=$config")
  fi
  ros2 launch sj_launch sim_controller_6dof_launch.py "${cfg_arg[@]}" path_type:="$path_type" rviz:="$rviz" plotjuggler:="$plotjuggler" duration:="$duration"
}


alias lscc='lsc --PATH=CIRCLE'
alias lscs='lsc --PATH=STRAIGHT'
alias lscq='lsc --PATH=SQUIRCLE'
alias lscx='lsc --PATH=COMPLEX'

alias lsc6c='lsc6 --PATH=CIRCLE'
alias lsc6s='lsc6 --PATH=STRAIGHT'
alias lsc6q='lsc6 --PATH=SQUIRCLE'
alias lsc6x='lsc6 --PATH=COMPLEX'
alias lsc6roll='lsc6 --CONFIG=/root/code/src/sj_launch/config/sim_controller_params_6dof_rollfun.yaml'

alias testd='SJ_TEST_LOG_DIR=/root/code/log/sj_test_results sudo bash test_docker.sh'

alias makepkg='ros2 pkg create --build-type ament_cmake' # see https://docs.ros.org/en/foxy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html

alias dep='rosdep install -i --from-path src --rosdistro kilted -y' # checking dependencies

alias t='tmux -f /root/code/tmux.conf'

# # Enable color prompt if possible
# if [ -x /usr/bin/tput ] && tput setaf 1 >/dev/null 2>&1; then
#     PS1='${debian_chroot:+($debian_chroot)}\[\033[01;32m\]\u@\h\[\033[00m\]:\[\033[01;34m\]\w\[\033[00m\]\$ '
# fi
