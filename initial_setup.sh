#!/usr/bin/env bash
# Unattended install: Klipper + Moonraker + Mainsail (via KIAUH's headless CLI)
# + FeedForwardFilamentCorrection.
# Run as your normal user (e.g. "pi"), not root.
# No passwordless sudo? Run with SUDO_PASSWORD='...' for a fully unattended
# install, or without it to be asked for the password once at the start.
# Set PRINTER_VERSION=mk3 for an MK3 (default: mk4).
set -e
 
PRINTER_VERSION="${PRINTER_VERSION:-mk4}"
case "$PRINTER_VERSION" in
  mk3|mk4) ;;
  *) echo "PRINTER_VERSION must be mk3 or mk4 (got '$PRINTER_VERSION')."; exit 1 ;;
esac
 
if [ "$EUID" -eq 0 ]; then echo "Don't run as root."; exit 1; fi
 
# Undo every temporary change on any exit, including Ctrl+C and kill.
SUDOERS="" RULE="" TIMER="" APT_WAIT=""
cleanup() {
  [ -n "$APT_WAIT" ] && sudo rm -f "$APT_WAIT"
  [ -n "$TIMER" ]    && sudo systemctl stop "$TIMER.timer" 2>/dev/null
  [ -n "$SUDOERS" ]  && sudo rm -f "$SUDOERS"   # last: later steps above need sudo
  [ -n "$RULE" ]     && rm -f "$RULE"
  true
}
trap cleanup EXIT
trap 'exit 1' INT TERM HUP   # make signals stop the script and run the cleanup
 
# KIAUH runs many sudo commands, some long after sudo's normal 15-minute
# timeout, so grant temporary passwordless sudo and remove it on exit.
if ! sudo -n true 2>/dev/null; then
  if [ -n "$SUDO_PASSWORD" ]; then
    echo "$SUDO_PASSWORD" | sudo -S -p '' -v || { echo "SUDO_PASSWORD is wrong."; exit 1; }
    unset SUDO_PASSWORD
  else
    sudo -v
  fi
  # Real login name, not $USER (which can be unset or spoofed). Filename uses
  # the UID because sudo silently ignores sudoers.d files with a '.' in them.
  ME="$(id -un)"
  SUDOERS="/etc/sudoers.d/99-install-klipper-$(id -u)"
  RULE="$(mktemp)"
  # Root only (not other users), and no environment passthrough.
  printf '%s ALL=(root) NOPASSWD: ALL\n' "$ME" > "$RULE"
  # Validate before installing: a broken sudoers file locks everyone out of sudo.
  sudo visudo -cqf "$RULE" || { rm -f "$RULE"; echo "sudoers check failed."; exit 1; }
  TIMER="remove-klipper-sudo-$(id -u)"
  sudo systemctl stop "$TIMER.timer" 2>/dev/null || true   # leftover from an earlier run
  # Install atomically with root ownership and 0440 from the first instant.
  sudo install -m 0440 -o root -g root "$RULE" "$SUDOERS"
  rm -f "$RULE"
  # Safety net if the script dies without running the trap (power loss, kill -9):
  # a one-off systemd timer deletes the rule after 2 hours regardless.
  sudo systemd-run --quiet --on-active=2h --unit="$TIMER" \
    rm -f "$SUDOERS" 2>/dev/null || echo "Note: couldn't schedule backup cleanup of $SUDOERS."
fi
 
export TERM="${TERM:-xterm}"   # KIAUH calls `clear`, which needs a TERM
 
# A fresh Pi runs automatic apt updates in the background for a while after
# boot. Make every apt call (ours and KIAUH's) wait up to 30 min for the lock
# instead of failing straight away. Removed again on exit.
APT_WAIT="/etc/apt/apt.conf.d/99-install-klipper-lock-wait"
echo 'DPkg::Lock::Timeout "1800";' | sudo tee "$APT_WAIT" >/dev/null
 
cd ~
sudo apt-get update
sudo apt-get install -y git python3 nginx
 
# KIAUH
[ -d kiauh ] || git clone https://github.com/dw-0/kiauh.git
git -C kiauh pull
 
# Klipper, Moonraker, Mainsail (skipped if already installed)
[ -d klipper ]  || ./kiauh/kiauh.sh install klipper --count 1 --create-example-cfg
[ -d moonraker ] || ./kiauh/kiauh.sh install moonraker --create-example-cfg
[ -d mainsail ] || ./kiauh/kiauh.sh install mainsail --install-config
 
# FeedForwardFilamentCorrection
source ~/klippy-env/bin/activate
which python3
pip3 install pandas numpy scipy h5py
cd ~/CSU_FeedForwardFilamentCorrection_Internal && python3 installer.py
 
# Printer config for the chosen model (copies printer.cfg etc. into ~/printer_data/config)
python3 "printer_configurations/config_installer_${PRINTER_VERSION}.py"
deactivate
 
sudo systemctl restart klipper
echo "Done! Open Mainsail at http://$(hostname -I | awk '{print $1}')"
echo  "Serial ports for printer.cfg [mcu] serial:"; ls /dev/serial/by-id/* 2>/dev/null || echo "  none found (is the printer plugged in?)"
echo "Reboot once so Klipper can access the printer's serial port."
 