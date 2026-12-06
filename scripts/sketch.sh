# Gnimu-CAN - vehicle CAN telemetry over BLE
# Copyright (C) 2026 Chris Halstead
# SPDX-License-Identifier: GPL-3.0-or-later

# Sourced by build.sh and flash.sh, from the repository's root. A firmware
# sketch is a folder code/<name>/ holding <name>.ino.
#
# resolve_sketch <name or "">: sets `sketch_name`, and `out`, its build
# folder under build/ (the name in lower case). With no name, the one sketch
# there is; with several, it lists them and exits.

sketch_names() {
  local d n
  for d in code/*/; do
    n="$(basename "$d")"
    [[ -f "$d$n.ino" ]] && echo "$n"
  done
  return 0
}

resolve_sketch() {
  local want="$1" names
  names="$(sketch_names)"
  if [[ -z "$want" ]]; then
    if [[ "$(grep -c . <<<"$names" || true)" -ne 1 ]]; then
      echo "Name the sketch, one of:" >&2
      echo "$names" >&2
      exit 2
    fi
    want="$names"
  fi
  if [[ ! -f "code/$want/$want.ino" ]]; then
    echo "No sketch code/$want/$want.ino; the sketches are:" >&2
    echo "$names" >&2
    exit 2
  fi
  sketch_name="$want"
  out="$(tr '[:upper:]' '[:lower:]' <<<"$want")"
}
