#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Release gate: fail if the last Quartus compile did not close timing.
#
# Quartus reports a timing violation as a Critical Warning, not an error,
# and still emits output_files/BeBox.rbf -- so a full compile can "succeed"
# while shipping a design that fails setup or hold at the slow corner.
# This check parses the TimeQuest summary and refuses any negative slack
# across Setup, Hold, Recovery, Removal, and Minimum Pulse Width.
#
#   ./scripts/check_timing.sh                 # checks output_files/BeBox.sta.summary
#   ./scripts/check_timing.sh path/to.summary # or an explicit summary file
set -eu

SUMMARY=${1:-$(dirname "$0")/../output_files/BeBox.sta.summary}

if [ ! -f "$SUMMARY" ]; then
	echo "*** timing summary not found: $SUMMARY"
	echo "    run a full Quartus compile first (quartus_sh --flow compile BeBox)"
	exit 1
fi

awk '
	/^Type +:/     { type=$0; sub(/^Type +: /,"",type) }
	/^Slack +:/    {
		slack=$3+0
		key=type; sub(/ '\''.*/,"",key)
		if (!(key in worst) || slack < worst[key]) { worst[key]=slack; wctx[key]=type }
		if (slack < 0) { bad++; printf "  VIOLATED  %+8.3f ns  %s\n", slack, type }
	}
	END {
		print "--- worst slack per corner & analysis type ---"
		for (k in worst) printf "  %-42s %+8.3f ns  %s\n", k, worst[k], wctx[k]
		if (bad) { print ""; printf "*** TIMING NOT CLOSED: %d violated path group(s)\n", bad; exit 1 }
		print ""; print "timing closed: all slacks non-negative"
	}
' "$SUMMARY"
