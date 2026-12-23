#!/usr/bin/env python3
"""The CPU ends on the bridge to S_AXI_HP0 (gateware/hp0.py) in simulation (Migen), no FPGA, against a model of the port
(sim_hp0_model.py). usage: ELIXIR_HLS=<elixir-hls> test/sim_hp0.py   (with the Python of `mix ehls.setup`)"""
import random

from sim_hp0_model import ADDRESS_WIDTH, DATA_WIDTH, HP0, NativeToAXI, axi, check
from hls_litex_blocks import CPUIn, CPUOut, SharedPort, end_port
from migen import Module, passive, run_simulation


def instances(n, apart=False):
    """n instances that give back what they take, their ends on the bridge as hls_litex puts them; `apart`: each end on a
    port of the bridge of its own."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    ends = {}
    for mode, end in (("read", CPUIn), ("write", CPUOut)):
        if apart:
            shared = [bridge.get_port(mode=mode, data_width=32) for _ in range(n)]
            ports = [end_port(s) for s in shared]
            ends[mode] = [end(p) for p in ports]
            dut.submodules += [SharedPort(s, [p]) for s, p in zip(shared, ports)] + ends[mode]
            continue
        shared = bridge.get_port(mode=mode, data_width=32)
        ports = [end_port(shared) for _ in range(n)]
        ends[mode] = [end(p) for p in ports]
        dut.submodules += [SharedPort(shared, ports)] + ends[mode]
    pairs = list(zip(ends["read"], ends["write"]))
    for i, o in pairs:
        dut.comb += i.source.connect(o.sink, omit={"last"})
    return dut, port, bridge, pairs


def transfer(end, base, words):
    yield end._enable.storage.eq(0)
    yield
    yield end._base.storage.eq(base & 0xFFFFFFFF)
    yield end._base_high.storage.eq(base >> 32)
    yield end._length.storage.eq(4 * words)
    yield end._enable.storage.eq(1)
    yield


def finished(end, limit=30000):
    for _ in range(limit):
        if (yield end.finished.status):
            return True
        yield
    return False


def copies(what, bases, sizes, seed, apart=False):
    """Each instance copies from its base to 1 MiB above it, all at the same time, a transfer after the other."""
    dut, port, bridge, pairs = instances(len(bases), apart)
    words, rand = {}, random.Random(seed)

    def one(i, base):
        din, dout = pairs[i]
        for j, size in enumerate(sizes[i]):
            sent = [rand.getrandbits(32) for _ in range(size)]
            words.update({base + 4 * k: w for k, w in enumerate(sent)})
            to = base + (1 << 20)
            words[to + 4 * size] = 0xA5A5A5A5
            yield from transfer(dout, to, size)
            yield from transfer(din, base, size)
            ok = yield from finished(dout)
            got = [words.get(to + 4 * k) for k in range(size)]     # as finished rises
            check(f"{what}: instance {i}, {size} words from {base:#x}", ok and got == sent and
                  words[to + 4 * size] == 0xA5A5A5A5, (ok, got[:2]))

    hp0 = HP0(port, words, seed)
    run_simulation(dut, [hp0.serve()] + [one(i, b) for i, b in enumerate(bases)])
    check(f"{what}: reads asked for ahead, to the bridge's limit at most", 16 < hp0.most <= bridge.reads * (len(bases) if apart else 1), hp0.most)


copies("one", [0x8_0760_0000], [[1, 2, 17, 300]], 1)
# a page below 4 GB and others above it, the same lower 32 bits among them
copies("three", [0x4000_0000, 0x8_4000_0000, 0x8_0760_0000], [[1, 5, 30], [300], [3, 1, 64]], 2)
# ports of the bridge of their own
copies("apart", [0x4000_0000, 0x8_4000_0000, 0x8_0760_0000], [[1, 5, 30], [300], [3, 1, 64]], 5, apart=True)

# an address the port refuses: the transfer ends, the error stays
dut, port, bridge, pairs = instances(1)


def refused():
    din, dout = pairs[0]
    for base, error in ((0x1000, 0), (0x2000, 1), (0x1000, 1)):
        yield from transfer(dout, base, 4)
        yield from transfer(din, 0x4000, 4)
        ok = yield from finished(dout)
        yield
        check(f"refused: to {base:#x}, error {error}", ok and (yield bridge.error.status) == error)


run_simulation(dut, [HP0(port, {}, 3, refuse={0x2008}).serve(), refused()])


def rate(n, size):
    """n inputs of `size` words, taken at once, from a port with 16 reads on their way that answers after 27 clocks (the PS's,
    measured): the words a clock, the transactions' lengths."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    shared = bridge.get_port(mode="read", data_width=32)
    ports = [end_port(shared) for _ in range(n)]
    ins = [CPUIn(p) for p in ports]
    dut.submodules += [SharedPort(shared, ports)] + ins
    got, clocks, bases = [[] for _ in ins], [0], [0x8_0000_0F80 + 0x10_0000 * i for i in range(n)]

    @passive
    def take(i):
        yield ins[i].source.ready.eq(1)
        while True:
            yield
            if (yield ins[i].source.valid):
                got[i].append((yield ins[i].source.data))

    def go():
        for i, base in zip(ins, bases):
            yield from transfer(i, base, size)
        for i in ins:
            while not (yield i.finished.status):
                clocks[0] += 1
                yield

    hp0 = HP0(port, {b + 4 * k: b + k & 0xFFFFFFFF for b in bases for k in range(size)}, 4, latency=(27, 27), reads=16, ready=1)
    run_simulation(dut, [hp0.serve(), go()] + [take(i) for i in range(n)])
    check(f"rate, {n} inputs of {size}: every word, in order", got == [[b + k & 0xFFFFFFFF for k in range(size)] for b in bases])
    return n * size / clocks[0], hp0.lengths


for n in (1, 2):
    words, lengths = rate(n, 1500)
    check("  a word nearly every clock", words > 0.93, f"{words:.2f}, {sum(lengths) / len(lengths):.1f} words a transaction")
words, lengths = rate(1, 5)
check("  a few words go as one, without waiting for more", sum(lengths) == 5 and len(lengths) <= 2, lengths)
print("OK")
