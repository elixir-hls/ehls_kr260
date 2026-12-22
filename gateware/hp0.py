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


class ReadBursts(LiteXModule):
    """The commands `cmd`, a word each, as transactions of up to `most` words whose addresses follow each other, none across
    a multiple of `page` words (AXI's 4 KiB). A transaction goes once it has `enough` words or no word follows in the next
    clock, and grows on while the port is busy with those before. The PS's port has only some 16 reads on their way at
    once, too few for a word each clock with one word in each; without `enough` the short ones of the start keep the places."""
    def __init__(self, cmd, most, page, enough=4):
        self.valid, self.ready, self.addr, self.len = Signal(), Signal(), Signal.like(cmd.addr), Signal(8)
        # the one that grows, behind the one offered, which may not change any more
        growing, addr, last = Signal(), Signal.like(cmd.addr), Signal(8)
        moves, joins, following = Signal(), Signal(), Signal.like(cmd.addr)
        self.comb += [
            moves.eq(growing & (~self.valid | self.ready) & ((last >= enough - 1) | ~(cmd.valid & joins))),
            joins.eq((cmd.addr == following) & (last != most - 1) & (cmd.addr[:(page - 1).bit_length()] != 0)),
            cmd.ready.eq(~growing | moves | joins),
        ]
        self.sync += [
            If(self.ready, self.valid.eq(0)),
            If(moves, self.valid.eq(1), self.addr.eq(addr), self.len.eq(last), growing.eq(0)),
            If(cmd.valid & cmd.ready,
                growing.eq(1),
                following.eq(cmd.addr + 1),
                If(growing & ~moves, last.eq(last + 1)).Else(addr.eq(cmd.addr), last.eq(0)),
            ),
        ]


class NativeToAXI(LiteXModule):
    """Stands where hls_litex takes the DMA engines' ports (`get_port`, as LiteDRAM's crossbar): one to read and one to
    write, on the AXI slave `port`. All transactions have the same ID, so data and responses
    come in the commands' order. A word written is a transaction of its own; words read in a row are joined (ReadBursts). The write port has `written`, a clock per response, by which an end knows its words
    are in memory (hls_litex_blocks.SharedPort). `reads`, `writes`: how many words may be on their way."""
    def __init__(self, port, writes=64, reads=64, burst=16):
        self.port, self.writes, self.reads, self.burst, self.taken = port, writes, reads, burst, set()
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
        if mode == "read":
            native.burst = self.burst
            self.bursts = cmd = ReadBursts(native.cmd, self.burst, 4096 >> bytes_log2)
            self.comb += channel.len.eq(cmd.len)
        else:
            cmd = native.cmd
        self.comb += [
            channel.valid.eq(cmd.valid),
            cmd.ready.eq(channel.ready),
            channel.addr.eq(Cat(Constant(0, bytes_log2), cmd.addr)),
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
