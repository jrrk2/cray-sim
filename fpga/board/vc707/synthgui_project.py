#!/usr/bin/env python3
"""Install the Cray X-MP as a synthgui project: copies the sources into
<synthgui>/projects/vc707_cray-src and writes <synthgui>/projects/vc707_cray.json, with the
flow steps of synthgui's VC707 CDC project.  Usage: synthgui_project.py SYNTHGUI_ROOT [SYS_DIV CLK_HZ]"""
import json, os, shutil, sys

root = os.path.abspath(os.path.expanduser(sys.argv[1]))
sys_div = sys.argv[2] if len(sys.argv) > 2 else "20.000"
clk_hz = sys.argv[3] if len(sys.argv) > 3 else "50000000"
here = os.path.dirname(os.path.abspath(__file__))
fpga = os.path.normpath(os.path.join(here, "..", ".."))
src = os.path.join(root, "projects", "vc707_cray-src")
os.makedirs(src, exist_ok=True)

files = ["rtl/cray_fpu_pipe.sv", "rtl/cray_cpu.sv", "rtl/cray_cluster.sv", "rtl/cray_xmp_top.sv",
         "board/vc707/uart.sv", "board/vc707/vc707_ctl.sv", "board/vc707/vc707_open_top.sv"]
for f in files + ["board/vc707/vc707_open.xdc", "board/vc707/demo.hex"]:
    shutil.copy2(os.path.join(fpga, f), src)

base = json.load(open(os.path.join(root, "projects", "vc707_cdc_eth.json")))
proj = dict(base)
proj.update({
    "name": "Cray X-MP CPU (pipelined FP units, 2 MB block RAM, UART)",
    "top": "vc707_open_top",
    "work": "~/synthgui-work/vc707_cray",
    "xdc": "{root}/projects/vc707_cray-src/vc707_open.xdc",
    "srcdir": "{root}/projects/vc707_cray-src",
    "sources": ["{root}/projects/vc707_cray-src/" + os.path.basename(f) for f in files],
    "incdirs": ["{root}/projects/vc707_cray-src"],
    "defines": ["SYNTHESIS", "SYS_DIV=" + sys_div, "CLK_HZ=" + clk_hz],
    "blackboxes": ["BUFG", "IBUFDS", "MMCME2_ADV", "RAMB36E1"],
})
proj.pop("bpi_bridge_dir", None)
proj["steps"] = [s for s in base["steps"] if s["id"] != "program_flash"]
with open(os.path.join(root, "projects", "vc707_cray.json"), "w") as fh:
    json.dump(proj, fh, indent=2)
    fh.write("\n")
print("wrote", os.path.join(root, "projects", "vc707_cray.json"), "and", src)
