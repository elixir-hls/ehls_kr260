"""The way from the FPGA to the processor's memory: the port S_AXI_HP0_FPD (saxigp2 of the PS), 32 bits wide, and what
the DMA engines of the CPU ends (hls_litex) see of it, LiteDRAM's native ports.

The port does not look into the processor's caches: the software cleans and invalidates them (ehls_nerves)."""
from migen import Cat, ClockSignal, Constant, If, Signal
from litedram.common import LiteDRAMNativePort
from litex.gen import LiteXModule
from litex.soc.interconnect import axi
from litex.soc.interconnect.csr import CSRStatus

DATA_WIDTH = 32       # the overlay sets the same (EHLS.KR260.Target)
ADDRESS_WIDTH = 49


def add_hp0(cpu):
    """The PS's S_AXI_HP0_FPD on `cpu` (LiteX's zynqmp, which has no such port), in the clock domain ps."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    cpu.config.update({"PSU__USE__S_AXI_GP2": 1, "PSU__SAXIGP2__DATA_WIDTH": DATA_WIDTH})
    params = {"i_saxihp0_fpd_aclk": ClockSignal("ps")}
    for name in ("aw", "ar"):
        channel = getattr(port, name)
        for field in ("id", "addr", "len", "size", "burst", "lock", "cache", "prot", "qos", "valid"):
            params[f"i_saxigp2_{name}{field}"] = getattr(channel, field)
        params[f"i_saxigp2_{name}user"] = 0
        params[f"o_saxigp2_{name}ready"] = channel.ready
    for field in ("data", "strb", "last", "valid"):
        params[f"i_saxigp2_w{field}"] = getattr(port.w, field)
    params["o_saxigp2_wready"] = port.w.ready
    for name, fields in (("b", ("id", "resp", "valid")), ("r", ("id", "data", "resp", "last", "valid"))):
        channel = getattr(port, name)
        for field in fields:
            params[f"o_saxigp2_{name}{field}"] = getattr(channel, field)
        params[f"i_saxigp2_{name}ready"] = channel.ready
    cpu.cpu_params.update(params)
    return port


class NativeToAXI(LiteXModule):
    """Stands where hls_litex takes the DMA engines' ports (`get_port`, as LiteDRAM's crossbar): one to read and one to
    write, on the AXI slave `port`. Each word is a transaction of its own; all have the same ID, so data and responses
    come in the commands' order. The write port has `written`, a clock per response, by which an end knows its words
    are in memory (hls_litex_blocks.SharedPort). `reads`, `writes`: how many words may be on their
    way (reads: 8 gave an end 128 MB/s on the board, 32 and more 242)."""
    def __init__(self, port, writes=64, reads=32):
        self.port, self.writes, self.reads, self.taken = port, writes, reads, set()
        self.error = CSRStatus(description="A transaction was refused (an address the port cannot reach), since the "
                                           "FPGA was loaded.")
        failed = (port.b.valid & port.b.ready & (port.b.resp != 0)) | (port.r.valid & port.r.ready & (port.r.resp != 0))
        self.sync += If(failed, self.error.status.eq(1))

    def get_port(self, mode, data_width=DATA_WIDTH, **_):
        assert mode in ("read", "write") and mode not in self.taken and data_width == self.port.data_width
        self.taken.add(mode)
        port = self.port
        bytes_log2 = (data_width // 8 - 1).bit_length()
        native = LiteDRAMNativePort(mode, port.address_width - bytes_log2, data_width)
        channel = port.ar if mode == "read" else port.aw
        self.comb += [
            channel.valid.eq(native.cmd.valid),
            native.cmd.ready.eq(channel.ready),
            channel.addr.eq(Cat(Constant(0, bytes_log2), native.cmd.addr)),
            channel.size.eq(bytes_log2),
            channel.burst.eq(0b01),       # INCR
            channel.cache.eq(0b0011),     # normal memory, not cached, bufferable
        ]
        if mode == "read":
            native.reads = self.reads
            self.comb += [
                native.rdata.valid.eq(port.r.valid),
                native.rdata.data.eq(port.r.data),
                port.r.ready.eq(native.rdata.ready),
            ]
        else:
            native.written, native.writes = Signal(), self.writes
            self.comb += [
                port.w.valid.eq(native.wdata.valid),
                port.w.data.eq(native.wdata.data),
                port.w.strb.eq(native.wdata.we),
                port.w.last.eq(1),
                native.wdata.ready.eq(port.w.ready),
                port.b.ready.eq(1),
                native.written.eq(port.b.valid),
            ]
        return native
