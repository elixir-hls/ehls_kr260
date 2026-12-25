"""The ways from the FPGA to the processor's memory, ports of the PS, and what the DMA engines (hls_litex) see of them,
LiteDRAM's native ports: S_AXI_HP0_FPD, 32 bits wide, for the CPU ends, and S_AXI_HP1_FPD, 128 bits wide at twice the circuits'
clock, for what the circuits read and write by its name: to them a port of 256 bits. S_AXI_HP3_FPD, S_AXI_HPC0_FPD and S_AXI_HPC1_FPD are
three more of these, to read.

The ports do not look into the processor's caches, the two HPC not either: what is read is marked as not cached. The software cleans and
invalidates them (ehls_nerves)."""
from migen import Array, Cat, ClockDomainsRenamer, ClockSignal, Constant, If, Mux, Signal, bits_for
from migen.genlib.roundrobin import SP_CE, RoundRobin
from litedram.common import LiteDRAMNativePort
from litex.gen import LiteXModule
from litex.soc.interconnect import axi, stream
from litex.soc.interconnect.csr import CSRStatus

DATA_WIDTH = 32       # the CPU ends' port, S_AXI_HP0_FPD; the overlay sets the same (EHLS.KR260.Target)
STORAGE_WIDTH = 128   # those of the data by its name; as well. Its clock is `fast` (soc.py), twice the circuits'
ADDRESS_WIDTH = 49


def add_hp(cpu, name, width, clock="ps"):
    """The PS's S_AXI_<name>_FPD (HP0 to HP3, HPC0, HPC1) on `cpu` (LiteX's zynqmp, which has no such port), in the clock domain `clock`.
    The PS calls it saxigp<n>."""
    port, gp = axi.AXIInterface(data_width=width, address_width=ADDRESS_WIDTH, id_width=6), ("HPC0", "HPC1", "HP0", "HP1", "HP2", "HP3").index(name)
    cpu.config.update({f"PSU__USE__S_AXI_GP{gp}": 1, f"PSU__SAXIGP{gp}__DATA_WIDTH": width})
    params = {f"i_saxi{name.lower()}_fpd_aclk": ClockSignal(clock)}
    for way in ("aw", "ar"):
        channel = getattr(port, way)
        for field in ("id", "addr", "len", "size", "burst", "lock", "cache", "prot", "qos", "valid"):
            params[f"i_saxigp{gp}_{way}{field}"] = getattr(channel, field)
        params[f"i_saxigp{gp}_{way}user"] = 0
        params[f"o_saxigp{gp}_{way}ready"] = channel.ready
    for field in ("data", "strb", "last", "valid"):
        params[f"i_saxigp{gp}_w{field}"] = getattr(port.w, field)
    params[f"o_saxigp{gp}_wready"] = port.w.ready
    for way, fields in (("b", ("id", "resp", "valid")), ("r", ("id", "data", "resp", "last", "valid"))):
        channel = getattr(port, way)
        for field in fields:
            params[f"o_saxigp{gp}_{way}{field}"] = getattr(channel, field)
        params[f"i_saxigp{gp}_{way}ready"] = channel.ready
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
    are in memory (hls_litex_blocks.SharedPort). `reads`, `writes`: how many words of one port may be on their way; `enough`: of ReadBursts."""
    def __init__(self, port, writes=64, reads=64, burst=16, enough=4):
        self.port, self.writes, self.reads, self.burst, self.enough = port, writes, reads, burst, enough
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
                # normal memory, not cached; a write answered by the memory itself, not from a buffer on the way: another port may read it then
                channel.cache.eq(0b0011 if channel is port.ar else 0b0010),
            ]
        if reads:
            self.bursts = [ReadBursts(n.cmd, self.burst, 4096 >> bytes_log2, self.enough) for n in reads]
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


class DoubledPort(LiteXModule):
    """NativeToAXI on an AXI slave `port` of the clock domain `fast`, twice as fast as sys, for users in sys: its ports are twice as wide as
    the AXI's, a word of theirs two words there, the lower half first. The clocks need not be in step: everything goes through FIFOs.
    Long reads go at the port's rate while an answer takes up to some 0.75 us (with four of these ports at work, by their rate, about 0.55): 16 transactions at
    once is all the port takes, so each is as long as it can be, and what they bring, 128 words of the users', may be on its way."""
    def __init__(self, port, fast="fast", reads=128, writes=64, burst=16):
        self.port, self.fast, self.reads, self.writes, self.burst = port, fast, reads, writes, burst
        self.bridge = ClockDomainsRenamer(fast)(NativeToAXI(port, writes=2 * writes, reads=2 * reads, burst=burst, enough=burst))

    def get_port(self, mode, data_width=None, **_):
        width = 2 * self.port.data_width
        assert data_width in (None, width)
        narrow = self.bridge.get_port(mode)
        wide = LiteDRAMNativePort(mode, narrow.address_width - 1, width)
        half, more = Signal(), {}
        cross = lambda layout, back=False, depth=16: stream.ClockDomainCrossing(
            layout, self.fast if back else "sys", "sys" if back else self.fast, depth=depth, buffered=True)
        # a command is two
        more["cmd"] = cmd = cross([("addr", wide.address_width)])
        self.comb += [
            cmd.sink.valid.eq(wide.cmd.valid), cmd.sink.addr.eq(wide.cmd.addr), wide.cmd.ready.eq(cmd.sink.ready),
            narrow.cmd.valid.eq(cmd.source.valid), narrow.cmd.we.eq(mode == "write"), narrow.cmd.last.eq(1),
            narrow.cmd.addr.eq(Cat(half, cmd.source.addr)), cmd.source.ready.eq(narrow.cmd.ready & half),
        ]
        sync = getattr(self.sync, self.fast)
        sync += If(narrow.cmd.valid & narrow.cmd.ready, half.eq(~half))
        if mode == "read":
            wide.reads, wide.burst = self.reads, self.burst // 2
            more["pair"] = pair = ClockDomainsRenamer(self.fast)(stream.Converter(self.port.data_width, width))
            more["rdata"] = rdata = cross([("data", width)], back=True)
            self.comb += [
                pair.sink.valid.eq(narrow.rdata.valid), pair.sink.data.eq(narrow.rdata.data), narrow.rdata.ready.eq(pair.sink.ready),
                rdata.sink.valid.eq(pair.source.valid), rdata.sink.data.eq(pair.source.data), pair.source.ready.eq(rdata.sink.ready),
                wide.rdata.valid.eq(rdata.source.valid), wide.rdata.data.eq(rdata.source.data), rdata.source.ready.eq(wide.rdata.ready),
            ]
        else:
            wide.written, wide.writes = Signal(), self.writes
            bytes_ = self.port.data_width // 8
            more["wdata"] = wdata = cross([("data", width), ("we", 2 * bytes_)])
            more["written"] = written = cross([("two", 1)], back=True)
            upper, second = Signal(), Signal()
            self.comb += [
                wdata.sink.valid.eq(wide.wdata.valid), wdata.sink.data.eq(wide.wdata.data), wdata.sink.we.eq(wide.wdata.we),
                wide.wdata.ready.eq(wdata.sink.ready),
                narrow.wdata.valid.eq(wdata.source.valid), wdata.source.ready.eq(narrow.wdata.ready & upper),
                narrow.wdata.data.eq(Mux(upper, wdata.source.data[width // 2:], wdata.source.data[:width // 2])),
                narrow.wdata.we.eq(Mux(upper, wdata.source.we[bytes_:], wdata.source.we[:bytes_])),
                # (at most one in two clocks of `fast`: never full)
                written.sink.valid.eq(narrow.written & second), written.source.ready.eq(1), wide.written.eq(written.source.valid),
            ]
            sync += [If(narrow.wdata.valid & narrow.wdata.ready, upper.eq(~upper)), If(narrow.written, second.eq(~second))]
        for name, m in more.items():
            setattr(self, f"{mode}{len(self.bridge.natives[mode]) - 1}_{name}", m)
        return wide
