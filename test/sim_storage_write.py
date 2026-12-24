#!/usr/bin/env python3
"""What writes data by its name (hls_litex_blocks.py WriteLists, WriteEngine) on the bridge to S_AXI_HP1 (gateware/hp0.py) in simulation (Migen), no
FPGA, against a model of the port (sim_hp0_model.py), which has a word only when its response comes: two writers sharing the port as in
hls_litex, elements of 2 and of 32 bytes. Once a count comes, a reader of the same port, or of another, reads the list at once: all of it is
there, over pages below and above 4 GB.
usage: ELIXIR_HLS=<elixir-hls> test/sim_storage_write.py   (with the Python of `mix ehls.setup`)"""
import random
from multiprocessing import Pool

from sim_hp0_model import ADDRESS_WIDTH, DATA_WIDTH, HP0, NativeToAXI, axi, check, simulate
from hp0 import STORAGE_WIDTH, DoubledPort
from hls_litex_blocks import SharedPort, StorageAlone, end_port
from migen import Module, passive

PAGE = 2 << 20


def bench(latency, ready, width, seed, apart):
    rnd = random.Random(seed)
    dut = Module()
    axis = [axi.AXIInterface(data_width=width, address_width=ADDRESS_WIDTH, id_width=6) for _ in range(1 + apart)]
    bridges = [NativeToAXI(port) if width == DATA_WIDTH else DoubledPort(port) for port in axis]
    dut.submodules += bridges
    to, back = bridges[0].get_port(mode="write"), bridges[-1].get_port(mode="read")
    sizes = [[2], [2] * 16]
    out, into = [end_port(to) for _ in sizes], [end_port(back) for _ in sizes]
    writers, readers = [StorageAlone(p, "write", s, 32) for p, s in zip(out, sizes)], [StorageAlone(p, "read", s, 32) for p, s in zip(into, sizes)]
    dut.submodules += writers + readers + [SharedPort(to, out), SharedPort(back, into)]
    pages = [[0x4000_0000, 0x8_7FE0_0000], [0x8_0060_0000, 0x5000_0000]]
    memory, rates = {}, {}

    def stream(sink, items):
        for d in items:
            yield sink.data.eq(d)
            yield sink.valid.eq(1)
            yield
            while not (yield sink.ready):
                yield
            yield sink.valid.eq(0)

    lists = [[], []]
    ranges = [[], []]

    @passive
    def feed(sink, queue):
        while True:
            if queue:
                yield from stream(sink, [queue.pop(0)])
            else:
                yield

    def user(k):
        w, r, values = writers[k], readers[k], len(sizes[k])
        edge = PAGE // (2 * values)
        for u in (w, r):
            for i, p in enumerate(pages[k]):
                yield from u.page_index.write(i)
                yield from u.page.write(p // PAGE)
            yield from u.size.write(2 * PAGE)
        for at, count in [(0, 5), (3, 9), (edge - 3, 7), (17, 1), (1, 0), (2 * edge - 4, 4), (100, 120)]:
            xs = [[rnd.getrandbits(16) for _ in range(values)] for _ in range(count)]
            for i, x in enumerate(xs):
                lists[k].append(sum(v << 32 * j for j, v in enumerate(x)) | 1 << 32 * values | int(i == count - 1) << 32 * (values + 1))
            if not count:
                lists[k].append(1 << 32 * (values + 1))
            ranges[k].append(at | count << 32)
            yield w.source.ready.eq(1)
            t = 0
            while True:
                yield
                t += 1
                if (yield w.source.valid):
                    break
                assert t < 20000, "no count"
            check(f"writer {k}, {width} bits: {at}, {count}: counted", (yield w.source.data) == count)
            rates[k] = count * 2 * values * 8 / (width if width == DATA_WIDTH else 2 * width) / t
            # at once
            yield r.sink.data.eq(at | count << 32)
            yield r.sink.valid.eq(1)
            yield r.source.ready.eq(1)
            yield w.source.ready.eq(0)
            got = []
            while True:
                yield
                if (yield r.sink.ready):
                    yield r.sink.valid.eq(0)
                if (yield r.source.valid):
                    d = yield r.source.data
                    if d >> 32 * values & 1:
                        got.append([d >> 32 * j & 0xFFFF for j in range(values)])
                    if d >> 32 * (values + 1) & 1:
                        break
            check(f"writer {k}, {width} bits: {at}, {count}: there when read at once", got == xs)

    models = [HP0(port, memory, seed + i, latency=latency, ready=ready) for i, port in enumerate(axis)]
    simulate(dut, models, [user(0), user(1)] + [f for k in (0, 1) for f in (feed(writers[k].sinks[0], lists[k]), feed(writers[k].sinks[1], ranges[k]))])
    return rates


def case(c):
    try:
        run(*c)
    except SystemExit:      # (check's: a pool waits for ever for a process that ends)
        raise RuntimeError("a check failed") from None


def run(width, steady, apart):
    if not steady:
        bench((20, 60), 0.7, width, 1, apart)
    else:
        # as the PS's: a response after 12 clocks; the long list of elements of 32 bytes, its wait included, beside the other writer
        rates = bench((12, 12), 1, width, 2, apart)
        width = width if width == DATA_WIDTH else 2 * width
        check(f"{width} bits: the port kept busy", rates[1] > 0.6, f"{rates[1]:.2f} words a clock")


if __name__ == "__main__":
    with Pool(4) as pool:
        pool.map(case, [(width, steady, apart) for width, apart in ((STORAGE_WIDTH, False), (STORAGE_WIDTH, True), (DATA_WIDTH, False)) for steady in (False, True)], chunksize=1)
    print("OK")
