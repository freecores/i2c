#!/bin/sh
# Runs tb.v with Icarus Verilog on rtl/verilog for several SCL rise times.
set -e
here=$(cd "$(dirname "$0")" && pwd)
rtl=$here/../../../rtl/verilog
work=$(mktemp -d)
trap 'rm -r "$work"' EXIT
iverilog -g2005 -I"$rtl" -o "$work/tb.vvp" -s tb "$here/tb.v" \
    "$rtl/i2c_master_top.v" "$rtl/i2c_master_byte_ctrl.v" "$rtl/i2c_master_bit_ctrl.v"
for rise in 0 3 6 10; do
  vvp -n "$work/tb.vvp" +rise=$rise | grep rise
done
