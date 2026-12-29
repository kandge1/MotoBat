#!/bin/bash
# Run dataset work only at night: pause at 09:00, resume at 21:00, every day.
#   bash tools/night_only.sh on     # set the two timers
#   bash tools/night_only.sh off    # remove them
#   bash tools/night_only.sh        # show them
# Uses tools/pause.sh / tools/resume.sh, so finished cases are kept; the case in progress at 09:00
# is redone at 21:00 (at most ~3 min). Pausing with nothing running, or resuming with nothing
# paused, does nothing. The timers are user timers: they last until `off`, a reboot, or logout.
# A laptop that is asleep at 21:00 resumes nothing until the next 21:00 (or bash tools/resume.sh).
cd "$(dirname "$0")/.." || exit 1
REPO=$(pwd)
case "$1" in
  on)
    systemctl --user stop motobat-night-pause.timer motobat-night-resume.timer 2>/dev/null
    systemd-run --user --unit=motobat-night-pause --on-calendar='*-*-* 09:00:00' bash "$REPO/tools/pause.sh"
    # KillMode=process: otherwise systemd kills the run resume.sh has just started as soon as
    # resume.sh itself exits (tested with a dummy run, 29 Dec 2026).
    systemd-run --user --unit=motobat-night-resume -p KillMode=process --on-calendar='*-*-* 21:00:00' bash "$REPO/tools/resume.sh"
    ;;
  off)
    systemctl --user stop motobat-night-pause.timer motobat-night-resume.timer 2>/dev/null
    echo "night-only timers removed"
    ;;
esac
systemctl --user list-timers 'motobat-night-*' --no-pager
