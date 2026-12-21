#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Stage the last Quartus build as a dated release, gated on timing closure.
#
# Quartus calls a compile "successful" even when it fails timing (a timing
# miss is a Critical Warning), and still writes output_files/BeBox.rbf.
# This script refuses to stage an RBF unless scripts/check_timing.sh passes.
#
#   ./release.sh             -> releases/BeBox_YYYYMMDD.rbf (or next free letter suffix)
#   ./release.sh tag         -> releases/BeBox-tag_YYYYMMDD.rbf
set -eu
cd "$(dirname "$0")"

RBF=output_files/BeBox.rbf
SOF=output_files/BeBox.sof
STA=output_files/BeBox.sta.summary

[ -f "$RBF" ] || { echo "*** no $RBF: run quartus_sh --flow compile BeBox first"; exit 1; }
[ -f "$STA" ] || { echo "*** no $STA: run quartus_sta BeBox first"; exit 1; }

if [ "$(stat -c %Y "$RBF")" -gt "$(stat -c %Y "$STA")" ]; then
	echo "*** $RBF is newer than $STA: its timing is unverified, re-run STA"
	exit 1
fi

echo "== timing gate =="
scripts/check_timing.sh "$STA" || { echo; echo "*** release REFUSED: timing not closed"; exit 1; }

mkdir -p releases
day=$(date +%Y%m%d)
if [ $# -ge 1 ]; then
	out="releases/BeBox-$1_${day}.rbf"
else
	out="releases/BeBox_${day}.rbf"
	[ -e "$out" ] && for s in a b c d e f g h i j k l m n o p q r s t u v w x y z; do
		out="releases/BeBox_${day}${s}.rbf"; [ -e "$out" ] || break
	done
fi
[ -e "$out" ] && { echo "*** $out already exists"; exit 1; }

cp "$RBF" "$out"
size=$(stat -c %s "$out")
md5=$(md5sum "$out" | awk '{print $1}')
sha256=$(sha256sum "$out" | awk '{print $1}')
built_ts=""
[ -f "$SOF" ] && built_ts=", from $(date -r "$SOF" '+%Y-%m-%d %H:%M')"

echo
echo "staged $out  (${size} bytes${built_ts})"
echo "  MD5:     ${md5}"
echo "  SHA-256: ${sha256}"
