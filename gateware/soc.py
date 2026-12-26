#!/usr/bin/env python3
"""
The SoC in the KR260's FPGA: LiteX's bus and registers behind the processor's AXI port HPM0, with the application's
circuits (elixir-hls' priv/backend/litex/hls_litex.py), whose DMA engines reach the memory by the ports of hp0.py.
Linux runs on the processor; it loads the FPGA part only, so nothing of the processor's configuration here takes
effect (the overlay sets the clock and the ports' widths).

usage: soc.py HW_DIR OUT_DIR [--no-build]
  HW_DIR   build/hw of mix ehls.compile
  OUT_DIR  csr.json, gateware/ehls.bit.bin, the reports
Environment: ELIXIR_HLS (its directory), EHLS_BLOCKS (the block packages' directories, ':'-separated), SYS_CLK_HZ.
"""
import argparse
import hashlib
import os
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ["ELIXIR_HLS"], "priv", "backend", "litex"))
sys.path.insert(0, HERE)

from migen import ClockDomain, ClockSignal, ResetSignal
from migen.genlib.resetsync import AsyncResetSynchronizer
from litex.gen import LiteXModule
from litex.soc.integration import export
from litex.soc.integration.soc import SoCRegion
from litex.soc.integration.soc_core import SoCCore
from litex_boards.platforms import xilinx_kr260

import hls_litex
import usp_litex
from hp0 import DATA_WIDTH, STORAGE_WIDTH, DoubledPort, NativeToAXI, add_hp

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
    """sys: the processor's pl_clk0 and its reset; fast: its pl_clk1, twice as fast, for the memory's ports of 128 bits (the overlay sets the rates).
    Between them only FIFOs of two clocks (hp0.DoubledPort)."""
    def __init__(self, cpu, sys_clk_freq):
        self.cd_sys = ClockDomain()
        self.cd_fast = ClockDomain()
        cpu.config.update({"PSU__FPGA_PL1_ENABLE": 1, "PSU__CRL_APB__PL1_REF_CTRL__FREQMHZ": 2 * sys_clk_freq / 1e6})
        cpu.cpu_params["o_pl_clk1"] = ClockSignal("fast")
        self.comb += [ClockSignal("sys").eq(ClockSignal("ps")), ResetSignal("sys").eq(ResetSignal("ps"))]
        self.specials += AsyncResetSynchronizer(self.cd_fast, ResetSignal("ps"))
        # (Vivado knows the two from the PS, of one PLL, and times what goes from one to the other within a clock of `fast`)


class SoC(SoCCore):
    def __init__(self, sys_clk_freq, hw_dir, packages):
        platform = xilinx_kr260.Platform()
        SoCCore.__init__(self, platform, sys_clk_freq, cpu_type="zynqmp", integrated_sram_size=0, with_uart=False,
                         ident=f"Elixir HLS on KR260 {design_id(hw_dir, packages)}",
                         ident_version=False)
        self.cpu.config.update(platform.psu_config)
        self.crg = _CRG(self.cpu, sys_clk_freq)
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
        # the DMA engines of the CPU ends: hls_litex takes their ports from soc.sdram.crossbar
        self.hp0 = NativeToAXI(add_hp(self.cpu, "HP0", DATA_WIDTH))
        # and those of what the circuits read by its name (EHLS.Storage) from soc.sdram.storage, four in turn, all written by the first. (Not
        # HP2, which has one way to the memory together with HP1: with it four are as fast alone, but slower beside a busy processor)
        self.hp1, self.hp3, self.hpc0, self.hpc1 = storage = [
            DoubledPort(add_hp(self.cpu, name, STORAGE_WIDTH, "fast")) for name in ("HP1", "HP3", "HPC0", "HPC1")]
        self.sdram = SimpleNamespace(crossbar=self.hp0, storage=storage)
        hls_litex.add_hls(self, hw_dir, packages, device=usp_litex)
        # (the circuits' own large memories, which hls_litex does not see: elixir-hls priv/pipeline_hw.py)
        platform.toolchain.pre_synthesis_commands.append("set_property verilog_define EHLS_ULTRARAM=1 [current_fileset]")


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
