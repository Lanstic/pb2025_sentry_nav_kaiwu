#!/usr/bin/env bash
# Keep both entry points under the same lock and ownership checks.
set -eo pipefail
tools="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
exec bash "$tools/start_nav.sh" stop
