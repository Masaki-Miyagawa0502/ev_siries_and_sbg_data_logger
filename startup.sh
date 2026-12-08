#!/usr/bin/env bash
set -euo pipefail

WS_PATH="~/CA1N/sbg_logger_ws-main"
AIS_WS_PATH="~/ais/ais_ws"
ARENA_PATH="~/marine_trailer_loading_ws"
SBG_LOGGER_WS_PATH="~/CA1N/sbg_logger_ws-main"
USE_SIM_TIME=false
DEBUG_MODE=false
BENCHMARK_MODE=false

WAIT_ROS='until ros2 node list >/dev/null 2>&1; do sleep 3; done'

SESSION="ros2_launches"

stop_session() {
  tmux has-session -t "$SESSION" 2>/dev/null || return 0

  # loggerにCtrl-Cを送り、ログ保存とシリアルポートのクローズを待つ。
  tmux send-keys -t "$SESSION:sensors.1" C-c 2>/dev/null || true

  for _ in {1..60}; do
    tmux has-session -t "$SESSION" 2>/dev/null || return 0
    pane_command=$(tmux display-message -p -t "$SESSION:sensors.1" \
      '#{pane_current_command}' 2>/dev/null || true)

    case "$pane_command" in
      python|python3)
        sleep 1
        ;;
      *)
        break
        ;;
    esac
  done

  tmux kill-session -t "$SESSION" 2>/dev/null || true
}

cleanup() {
  stop_session
  ros2 daemon stop 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* 2>/dev/null || true
  rm -f /dev/shm/sem.fastrtps_port* 2>/dev/null || true
}

trap cleanup EXIT INT TERM

stop_session
tmux new-session -d -s "$SESSION" -n "bash"

# Custom key-table
tmux bind-key -n F4 previous-window
tmux bind-key -n F5 next-window
tmux bind-key -n F8 kill-session
tmux bind-key -n M-Left select-pane -L
tmux bind-key -n M-Right select-pane -R
tmux bind-key -n M-Up select-pane -U
tmux bind-key -n M-Down select-pane -D

# Custom theme
tmux set-option -g mouse on
tmux set-option -g aggressive-resize on
tmux set-option -g default-terminal "tmux-256color"
tmux set-option -g pane-border-style fg=colour238
tmux set-option -g pane-active-border-style fg=colour81
tmux set-option -g status on
tmux set-option -g status-style bg=colour234,fg=colour250
tmux set-option -g pane-border-status top
tmux set-option -g pane-border-format "#{?pane_active,#[fg=colour81],#[fg=colour245]}#[align=centre] #T #[default]"

# Status bar
tmux set-option -g status-interval 2
tmux set-option -g status-left-length 60
tmux set-option -g status-left "#[fg=colour81] ROS2 "
tmux set-option -g status-right-length 80
tmux set-option -g status-right "\
#[fg=colour245]| distro=#(echo \$ROS_DISTRO) \
#[fg=colour245]| domain=#(echo \${ROS_DOMAIN_ID:-0}) \
#[fg=colour245]| %Y-%m-%d %H:%M \
"
tmux set-window-option -g window-status-style fg=colour244,bg=colour234
tmux set-window-option -g window-status-current-style fg=colour231,bg=colour31,bold
tmux set-option -g message-style fg=colour231,bg=colour31

#region Default Window
tmux send-keys -t "$SESSION:bash" \
  "clear; \
   echo -e '\e[36m=== tmux custom shortcuts ===\e[0m'; \
   echo -e '\e[33mF4\e[0m  : Previous tab'; \
   echo -e '\e[33mF5\e[0m  : Next tab'; \
   echo -e '\e[33mF8\e[0m  : Exit tmux session'; \
   echo -e '\e[33mEsc + Arrow\e[0m : Move between panes'; \
  " C-m
tmux select-pane -t "$SESSION:bash.0" -T "bash"
#endregion

# region drivers
tmux new-window -t "$SESSION" -n "sensors"

tmux split-window -v -t "$SESSION:sensors"

tmux send-keys -t "$SESSION:sensors.0" \
  "source /opt/ros/jazzy/setup.bash; \
   source $SBG_LOGGER_WS_PATH/ros2_ws/install/setup.bash; \
   sleep 10; \
   ros2 launch sbg_bringup_with_logger sensors_bringup.launch.py" C-m
tmux select-pane -t "$SESSION:sensors.0" -T "sbg_ellipse_d"

tmux split-window -v -t "$SESSION:sensors"

tmux send-keys -t "$SESSION:sensors.1" \
  "unset http_proxy;
   unset https_proxy;
   source /opt/ros/jazzy/setup.bash;
   source $SBG_LOGGER_WS_PATH/ros2_ws/install/setup.bash;
   source $SBG_LOGGER_WS_PATH/.venv/bin/activate;
   python sbg_logger/src/main.py" C-m
tmux select-pane -t "$SESSION:sensors.1" -T "logger"

tmux select-layout -t "$SESSION:sensors" tiled
#endregion

tmux select-window -t "$SESSION:sensors"

tmux attach -t "$SESSION"