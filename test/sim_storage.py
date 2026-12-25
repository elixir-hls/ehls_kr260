#!/usr/bin/env python3
"""What reads data by its name (hls_litex_blocks.py ReadLists, ReadEngine) on the bridge to S_AXI_HP1 (gateware/hp0.py) in simulation (Migen),
no FPGA, against a model of the port (sim_hp0_model.py): pages below and above 4 GB, two readers at the same time, sharing the port as
in hls_litex, beside a CPU end on a port of its own; then all three on one port of 32 bits.
usage: ELIXIR_HLS=<elixir-hls> test/sim_storage.py   (with the Python of `mix ehls.setup`)"""
from multiprocessing import Pool

from sim_hp0_model import ADDRESS_WIDTH, DATA_WIDTH, HP0, NativeToAXI, axi, check, simulate
from hp0 import STORAGE_WIDTH, DoubledPort
from hls_litex_blocks import CPUIn, SharedPort, StorageAlone, end_port
from migen import Module, passive

PAGE = 2 << 20
EDGE = PAGE // 16        # a page, in elements


class Memory(dict):
    """A word is its address's, so that a wrong one shows."""
    def get(self, at, default=None):
        return (at >> 21) * 0x9E3779B1 + (at & PAGE - 1) & 0xFFFFFFFF


RANGES = [(0, 40), (EDGE - 3, 6), (2 * EDGE - 1, 2), (7, 0), (2 * EDGE + 5, 300)]


def bench(latency, reads, ready, stalls, width=STORAGE_WIDTH, ranges=RANGES):
    """The clocks the readers took."""
    dut = Module()
    widths = [DATA_WIDTH] if width == DATA_WIDTH else [DATA_WIDTH, width]
    axis = [axi.AXIInterface(data_width=w, address_width=ADDRESS_WIDTH, id_width=6) for w in widths]
    bridges = [NativeToAXI(port) if port is axis[0] else DoubledPort(port) for port in axis]
    dut.submodules += bridges
    end, shared = bridges[0].get_port(mode="read", data_width=32), bridges[-1].get_port(mode="read")
    ports = [end_port(shared) for _ in range(2)]
    dut.submodules += SharedPort(shared, ports)
    readers = [StorageAlone(p, "read", [1] * 16, 8) for p in ports]
    ends = [end_port(end)]
    cpu = CPUIn(ends[0])
    dut.submodules += readers + [SharedPort(end, ends), cpu]
    pages = [0x4000_0000, 0x8_7FE0_0000, 0x8_0060_0000]
    memory, clocks = Memory(), [0]

    def wanted():
        for at, count in ranges:
            if not count:
                yield 0, 0, 1
            for i in range(at, at + count):
                words = [memory.get(pages[i // EDGE] + i % EDGE * 16 + 4 * w) for w in range(4)]
                yield sum(w << 32 * j for j, w in enumerate(words)), 1, int(i == at + count - 1)

    def reader(r, got):
        yield from r.hold.write(1)
        assert not (yield r.busy.status)
        for i, p in enumerate(pages):
            yield from r.page_index.write(i)
            yield from r.page.write(p // PAGE)
        yield from r.size.write(3 * PAGE)
        yield from r.hold.write(0)
        n, t = len(list(wanted())), 0
        while len(got) < n and t < 60000:
            yield r.source.ready.eq(not stalls or t % 3 != 0)
            yield
            t += 1
            if (yield r.source.valid) and (yield r.source.ready):
                d = yield r.source.data
                got.append((d & (1 << 128) - 1, d >> 128 & 0xFF, d >> 136 & 0xFF))
        clocks[0] = t

    @passive
    def feed(r):
        for at, count in ranges:
            yield r.sink.data.eq(at | count << 32)
            yield r.sink.valid.eq(1)
            yield
            while not (yield r.sink.ready):
                yield
            yield r.sink.valid.eq(0)

    sent = []

    def transfer():
        yield cpu._base.storage.eq(0x0060_0000)
        yield cpu._base_high.storage.eq(8)
        yield cpu._length.storage.eq(4 * 500)
        yield cpu._enable.storage.eq(1)
        yield cpu.source.ready.eq(1)
        while len(sent) < 500:
            yield
            if (yield cpu.source.valid):
                sent.append((yield cpu.source.data))

    gots = [[], []]
    models = [HP0(port, memory, 6, latency=latency, reads=reads, ready=ready) for port in axis]
    simulate(dut, models, [transfer()] + [f for r, g in zip(readers, gots) for f in (reader(r, g), feed(r))])
    for i, got in enumerate(gots):
        check(f"reader {i}: its lists, over pages below and above 4 GB", got == list(wanted()), len(got))
    check("the CPU end beside them", sent == [memory.get(0x8_0060_0000 + 4 * k) for k in range(500)])
    return clocks[0]


def case(c):
    try:
        run(*c)
    except SystemExit:      # (check's: a pool waits for ever for a process that ends)
        raise RuntimeError("a check failed") from None


def run(width, steady):
    if steady == "far":
        # the PS's with four such ports at work, an answer after 0.55 us: 700 elements in a row for each reader, half a word each
        clocks = bench((110, 110), 16, 1, False, width, [(0, 700)])
        check("long reads, answers after 0.55 us", 700 / clocks > 0.85, f"{700 / clocks:.2f} words a clock")
    elif not steady:
        bench((20, 60), 1000, 0.7, True, width)
    else:
        # the PS's: 16 reads on their way, an answer after 27 clocks; a word a clock of the port, for the two and at 32 bits the CPU end
        clocks = bench((27, 27), 16, 1, False, width)
        size = 1 if width == DATA_WIDTH else 2 * width // 32
        words = 2 * 4 * (40 + 6 + 2 + 300) / size + (500 if size == 1 else 0)
        check(f"the readers' port, {32 * size} bits to them, kept busy", words / clocks > 0.8, f"{words / clocks:.2f} words a clock")


if __name__ == "__main__":
    with Pool(4) as pool:
        pool.map(case, [(width, steady) for width in (STORAGE_WIDTH, DATA_WIDTH) for steady in (False, True)] + [(STORAGE_WIDTH, "far")], chunksize=1)
    print("OK")
