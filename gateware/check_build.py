#!/usr/bin/env python3
"""Refuses a build of Vivado's whose timing or routing is not met (LiteX's flow writes the bitstream all the same).
usage: check_build.py <soc dir>"""
import os
import re
import sys

gw = os.path.join(sys.argv[1], "gateware")
read = lambda name: open(os.path.join(gw, name)).read()

rows = read("ehls_timing.rpt").split("Design Timing Summary", 1)[1].splitlines()
head = next(i for i, l in enumerate(rows) if "WNS(ns)" in l)
names = re.split(r"\s{2,}", rows[head].strip())
values = dict(zip(names, rows[head + 2].split()))
bad = []
for name, what in (("WNS(ns)", "setup"), ("WHS(ns)", "hold"), ("WPWS(ns)", "pulse width")):
    if values[name] != "NA" and float(values[name]) < 0:
        bad.append(f"{what}: slack {values[name]} ns")
errors = re.search(r"# of nets with routing errors\.*\s*:\s*(\d+)", read("ehls_route_status.rpt"))
if not errors or int(errors.group(1)):
    bad.append(f"routing: {errors.group(1) if errors else '?'} nets with errors")

used = {m[0]: m[1] for m in re.findall(r"^\|\s*(CLB LUTs|CLB Registers|Block RAM Tile|DSPs)\s*\|\s*([\d.]+)", read("ehls_utilization_place.rpt"), re.M)}
print("resources: " + ", ".join(f"{v} {k}" for k, v in used.items()))
print(f"timing: setup slack {values['WNS(ns)']} ns, hold slack {values['WHS(ns)']} ns")
if bad:
    sys.exit("NOT OK: " + "; ".join(bad))
