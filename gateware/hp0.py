"""The ways from the FPGA to the processor's memory, ports of the PS, and what the DMA engines (hls_litex) see of them,
LiteDRAM's native ports: S_AXI_HP0_FPD, 32 bits wide, for the CPU ends, and S_AXI_HP1_FPD, 128 bits wide, for what the
circuits read by its name.

The ports do not look into the processor's caches: the software cleans and invalidates them (ehls_nerves)."""
from migen import Array, Cat, ClockSignal, Constant, If, Signal, bits_for
from migen.genlib.roundrobin import SP_CE, RoundRobin
from litedram.common import LiteDRAMNativePort
from litex.gen import LiteXModule
from litex.soc.interconnect import axi, stream
from litex.soc.interconnect.csr import CSRStatus

DATA_WIDTH = 32       # the CPU ends' port, S_AXI_HP0_FPD; the overlay sets the same (EHLS.KR260.Target)
STORAGE_WIDTH = 128   # the readers', S_AXI_HP1_FPD; as well
ADDRESS_WIDTH = 49


def add_hp(cpu, n, width):
    """The PS's S_AXI_HP<n>_FPD on `cpu` (LiteX's zynqmp, which has no such port), in the clock domain ps. The PS calls it
    saxigp<n + 2>."""
    port, gp = axi.AXIInterface(data_width=width, address_width=ADDRESS_WIDTH, id_width=6), n + 2
    cpu.config.update({f"PSU__USE__S_AXI_GP{gp}": 1, f"PSU__SAXIGP{gp}__DATA_WIDTH": width})
    params = {f"i_saxihp{n}_fpd_aclk": ClockSignal("ps")}
    for name in ("aw", "ar"):
        channel = getattr(port, name)
        for field in ("id", "addr", "len", "size", "burst", "lock", "cache", "prot", "qos", "valid"):
            params[f"i_saxigp{gp}_{name}{field}"] = getattr(channel, field)
        params[f"i_saxigp{gp}_{name}user"] = 0
        params[f"o_saxigp{gp}_{name}ready"] = channel.ready
    for field in ("data", "strb", "last", "valid"):
        params[f"i_saxigp{gp}_w{field}"] = getattr(port.w, field)
    params[f"o_saxigp{gp}_wready"] = port.w.ready
    for name, fields in (("b", ("id", "resp", "valid")), ("r", ("id", "data", "resp", "last", "valid"))):
        channel = getattr(port, name)
        for field in fields:
            params[f"o_saxigp{gp}_{name}{field}"] = getattr(channel, field)
        params[f"i_saxigp{gp}_{name}ready"] = channel.ready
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
    """Stands where hls_litex takes the DMA engines' ports (`get_port`, as LiteDRAM's crossbar), on the AXI slave `port`: as
    many to read and to write as are asked for, taking turns by the transaction, each with an ID of its own. The data and
    the responses of one come in its commands' order. A word written is a transaction of its own; words read in a row are
    joined (ReadBursts). A port to write has `written`, a clock per response, by which its user knows its words
    are in memory (hls_litex_blocks.SharedPort). `reads`, `writes`: how many words of one port may be on their way."""
    def __init__(self, port, writes=64, reads=64, burst=16):
        self.port, self.writes, self.reads, self.burst = port, writes, reads, burst
        self.natives = {"read": [], "write": []}
        self.error = CSRStatus(description="A transaction was refused (an address the port cannot reach), since the "
                                           "FPGA was loaded.")
        failed = (port.b.valid & port.b.ready & (port.b.resp != 0)) | (port.r.valid & port.r.ready & (port.r.resp != 0))
        self.sync += If(failed, self.error.status.eq(1))

    def get_port(self, mode, data_width=None, **_):
        data_width = data_width or self.port.data_width
        assert mode in self.natives and data_width == self.port.data_width and not self.finalized
        bytes_log2 = (data_width // 8 - 1).bit_length()
        native = LiteDRAMNativePort(mode, self.port.address_width - bytes_log2, data_width)
        if mode == "read":
            native.burst, native.reads = self.burst, self.reads
        else:
            native.written, native.writes = Signal(), self.writes
        self.natives[mode].append(native)
        assert len(self.natives[mode]) <= 2**len(self.port.ar.id)
        return native

    def do_finalize(self):
        port, bytes_log2 = self.port, (self.port.data_width // 8 - 1).bit_length()
        reads, writes = self.natives["read"], self.natives["write"]
        for channel in ([port.ar] if reads else []) + ([port.aw] if writes else []):
            self.comb += [
                channel.size.eq(bytes_log2),
                channel.burst.eq(0b01),       # INCR
                channel.cache.eq(0b0011),     # normal memory, not cached, bufferable
            ]
        if reads:
            self.bursts = [ReadBursts(n.cmd, self.burst, 4096 >> bytes_log2) for n in reads]
            self.submodules += self.bursts
            turn = self._turns(port.ar, self.bursts)
            self.comb += [
                port.ar.len.eq(Array(b.len for b in self.bursts)[turn]),
                port.r.ready.eq(Array(n.rdata.ready for n in reads)[port.r.id] if len(reads) > 1 else reads[0].rdata.ready),
            ]
            for i, n in enumerate(reads):
                self.comb += [n.rdata.valid.eq(port.r.valid & self._own(port.r, i, reads)), n.rdata.data.eq(port.r.data)]
        if writes:
            self.comb += [port.w.last.eq(1), port.b.ready.eq(1)]
            for i, n in enumerate(writes):
                self.comb += n.written.eq(port.b.valid & self._own(port.b, i, writes))
            if len(writes) == 1:
                self._turns(port.aw, [writes[0].cmd])
                turn, known = 0, 1
            else:
                # the data goes in the order of the addresses: whose they were
                self.owners = owners = stream.SyncFIFO([("id", bits_for(len(writes) - 1))], self.writes)
                taken = port.aw.valid & port.aw.ready
                turn = self._turns(port.aw, [n.cmd for n in writes], room=owners.sink.ready)
                self.comb += [owners.sink.valid.eq(taken), owners.sink.id.eq(turn),
                              owners.source.ready.eq(port.w.valid & port.w.ready)]
                turn, known = owners.source.id, owners.source.valid
            data = [n.wdata for n in writes]
            self.comb += [
                port.w.valid.eq(known & Array(d.valid for d in data)[turn]),
                port.w.data.eq(Array(d.data for d in data)[turn]),
                port.w.strb.eq(Array(d.we for d in data)[turn]),
            ]
            for i, d in enumerate(data):
                self.comb += d.ready.eq(port.w.ready & known & (turn == i))

    @staticmethod
    def _own(channel, i, natives):
        return channel.id == i if len(natives) > 1 else 1

    def _turns(self, channel, asking, room=1):
        """The addresses of `asking` (valid, ready, addr) on `channel`, one after the other; whose turn it is. An address
        offered stays until it is taken."""
        shift = (self.port.data_width // 8 - 1).bit_length()
        if len(asking) == 1:
            turn = 0
        else:
            rr = RoundRobin(len(asking), SP_CE)
            self.submodules += rr
            turn = rr.grant
            self.comb += [rr.request.eq(Cat(*[a.valid for a in asking])), rr.ce.eq(~channel.valid | channel.ready)]
        self.comb += [
            channel.valid.eq(Array(a.valid for a in asking)[turn] & room),
            channel.addr.eq(Cat(Constant(0, shift), Array(a.addr for a in asking)[turn])),
            channel.id.eq(turn),
        ]
        for i, a in enumerate(asking):
            self.comb += a.ready.eq(channel.ready & room & (turn == i))
        return turn
