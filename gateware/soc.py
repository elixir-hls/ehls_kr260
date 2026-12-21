#!/usr/bin/env python3
"""
The SoC in the KR260's FPGA: LiteX's bus and registers behind the processor's AXI port HPM0, with the application's
circuits (elixir-hls' priv/backend/litex/hls_litex.py). Linux runs on the processor; it loads the FPGA part only, so
nothing of the processor's configuration here takes effect (the overlay sets the clock and the port's width).

usage: soc.py HW_DIR OUT_DIR [--no-build]
  HW_DIR   build/hw of mix ehls.compile
  OUT_DIR  csr.json, gateware/ehls.bit.bin, the reports
Environment: ELIXIR_HLS (its directory), EHLS_BLOCKS (the block packages' directories, ':'-separated), SYS_CLK_HZ.
"""
import argparse
import hashlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ["ELIXIR_HLS"], "priv", "backend", "litex"))
sys.path.insert(0, HERE)

from migen import ClockDomain, ClockSignal, ResetSignal
from litedram.common import LiteDRAMNativePort
from litex.gen import LiteXModule
from litex.soc.integration import export
from litex.soc.integration.soc import SoCRegion
from litex.soc.integration.soc_core import SoCCore
from litex_boards.platforms import xilinx_kr260

import hls_litex
import usp_litex

# the processor's port HPM0 in its address map: only this window reaches the FPGA through it
HPM0 = (0xA0000000, 0x10000000)


def design_id(hw_dir, packages):
    """What tells this design from another, for the check when it is loaded: a hash of the files it is made of. Not
    LiteX's build time, which a reproducible build (SOURCE_DATE_EPOCH, as Nerves sets it) makes the same for all."""
    priv = os.path.join(os.environ["ELIXIR_HLS"], "priv")
    dirs = [hw_dir, HERE, os.path.join(priv, "backend", "litex"), os.path.join(priv, "verilog")]
    dirs += [os.path.join(p, "gateware") for p in packages]
    h = hashlib.sha256(os.environ.get("SYS_CLK_HZ", "").encode())
    for d in dirs:
        for root, _, names in sorted(os.walk(d)):
            for name in sorted(names):
                if name.endswith((".sv", ".v", ".json", ".py", ".txt")) and not name.startswith("sim_") \
                        and name not in ("sources.txt", "emitted.txt", "found.txt", "modules.txt"):
                    data = open(os.path.join(root, name), "rb").read()
                    h.update(f"{name} {len(data)}\n".encode() + data)
    return h.hexdigest()[:16]


class _CRG(LiteXModule):
    """sys: the processor's pl_clk0 and its reset (the overlay sets the rate)."""
    def __init__(self):
        self.cd_sys = ClockDomain()
        self.comb += [ClockSignal("sys").eq(ClockSignal("ps")), ResetSignal("sys").eq(ResetSignal("ps"))]


class _NoMemory:
    """Stands where hls_litex takes the ports of the DMA engines (soc.sdram.crossbar): there is no way from the FPGA to
    the memory yet, so nobody answers them. An input still takes elements one by one from the CPU; ehls_nerves starts
    no DMA, and stops a build with an output to the CPU."""
    def __init__(self):
        self.crossbar = self

    def get_port(self, mode="both", data_width=32, **_):
        return LiteDRAMNativePort(mode, address_width=30, data_width=data_width)


class SoC(SoCCore):
    def __init__(self, sys_clk_freq, hw_dir, packages):
        platform = xilinx_kr260.Platform()
        self.crg = _CRG()
        SoCCore.__init__(self, platform, sys_clk_freq, cpu_type="zynqmp", integrated_sram_size=0, with_uart=False,
                         ident=f"Elixir HLS on KR260 {design_id(hw_dir, packages)}",
                         ident_version=False)
        self.cpu.config.update(platform.psu_config)
        # LiteX wants the processor's memories named; no software is built for them
        self.bus.add_region("sram", SoCRegion(origin=self.cpu.mem_map["sram"], size=0x80000000))
        self.bus.add_region("rom", SoCRegion(origin=self.cpu.mem_map["rom"], size=0x4000000, linker=True))
        # what the packages put on the bus goes where HPM0 reaches (LiteX's own choice begins at 0x80000000, another
        # port), after the registers: their region is only known to the bus once the SoC is finished
        base, size = HPM0
        csr_size = 2**self.csr.address_width * 4
        self.bus.io_regions = {
            "io_packages": SoCRegion(origin=base + csr_size, size=size - csr_size, cached=False),
            "io_csr": SoCRegion(origin=base, size=csr_size, cached=False),
        }
        self.sdram = _NoMemory()
        hls_litex.add_hls(self, hw_dir, packages, device=usp_litex)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("hw_dir")
    parser.add_argument("out_dir")
    parser.add_argument("--no-build", action="store_true", help="the Verilog and csr.json only, without Vivado")
    args = parser.parse_args()
    packages = [p for p in os.environ.get("EHLS_BLOCKS", "").split(":") if p]
    soc = SoC(float(os.environ.get("SYS_CLK_HZ", 100e6)), args.hw_dir, packages)
    # not LiteX's Builder: it writes the software's files too, and wants the C library for them
    gateware = os.path.join(os.path.abspath(args.out_dir), "gateware")
    os.makedirs(gateware, exist_ok=True)
    soc.platform.output_dir = os.path.abspath(args.out_dir)
    soc.finalize()
    with open(os.path.join(args.out_dir, "csr.json"), "w") as f:
        f.write(export.get_csr_json(soc=soc, csr_regions=soc.csr_regions, constants=soc.constants,
                                    mem_regions=soc.mem_regions))
    soc.build(build_dir=gateware, build_name="ehls", run=not args.no_build)


if __name__ == "__main__":
    main()
