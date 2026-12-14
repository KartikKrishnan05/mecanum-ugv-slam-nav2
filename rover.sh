#!/bin/bash
# Start the robot stack in tmux (via .tmuxinator.yml). It survives SSH disconnects.
#
#   ./rover.sh [mode] [teleop]   start, or reattach if already running
#        mode:   idle (default) | mapping | nav | slam_nav
#        teleop: keyboard (default) | joystick | none
#   ./rover.sh stop              Ctrl-C every node, then close the session
#
# Inside: Ctrl-b d detaches, Ctrl-b <arrow> changes pane, Ctrl-b n next window,
# Ctrl-b z zooms the current pane, Ctrl-b [ scrolls (q to leave).
set -e
cd "$(dirname "$(readlink -f "$0")")"

if ! command -v tmuxinator > /dev/null; then
    echo "tmuxinator is missing: sudo apt install tmux tmuxinator" >&2
    exit 1
fi

if [ "$1" = stop ]; then
    # Done here, not with `tmuxinator stop -p` (missing in Ubuntu's tmuxinator 3.1).
    # Ctrl-C every pane so the nodes stop the motors and the LiDAR, then close.
    tmux has-session -t rover 2> /dev/null || { echo "rover is not running"; exit 0; }
    for pane in $(tmux list-panes -s -t rover -F '#{pane_id}'); do
        tmux send-keys -t "$pane" C-c
    done
    for _ in $(seq 20); do  # up to 10 s for the launches to exit
        pgrep -u "$(id -u)" -f 'ros2 (launch|run) rover' > /dev/null || break
        sleep 0.5
    done
    tmux kill-session -t rover
    echo "rover stopped"
    exit 0
fi

if tmux has-session -t rover 2> /dev/null; then
    if [ $# -gt 0 ]; then
        echo "The rover session is already running; reattaching with its old mode." >&2
        echo "For a new mode: ./rover.sh stop, then ./rover.sh $*" >&2
        sleep 2
    fi
else
    case "${1:-idle}" in
        idle | mapping | nav | slam_nav) ;;
        *) echo "Unknown mode '$1' (idle, mapping, nav, slam_nav)" >&2; exit 1 ;;
    esac
    case "${2:-keyboard}" in
        keyboard | joystick | none) ;;
        *) echo "Unknown teleop '$2' (keyboard, joystick, none)" >&2; exit 1 ;;
    esac
fi

if ! tmux has-session -t rover 2> /dev/null; then
    tmuxinator start -p .tmuxinator.yml --no-attach mode="${1:-idle}" teleop="${2:-keyboard}"
fi
# Mouse: click a pane to focus it, drag borders to resize, scroll to see history.
# (To select text for copying, hold Option in iTerm2 / Fn in Terminal.app.)
tmux set-option -t rover mouse on > /dev/null
[ -t 1 ] && exec tmux attach -t rover
echo "rover is running; attach with: tmux attach -t rover"
