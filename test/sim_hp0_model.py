"""A model of the processor's port S_AXI_HP0 for the simulations: address, data and responses each at their own pace, a word in
memory only when its response comes."""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ["ELIXIR_HLS"], "priv", "backend", "litex"))
sys.path.insert(0, os.path.join(HERE, "..", "gateware"))

from litex.soc.interconnect import axi
from migen import ClockDomain, passive, run_simulation

from hp0 import ADDRESS_WIDTH, DATA_WIDTH, NativeToAXI


def check(what, cond, info=""):
    print(("ok  " if cond else "FAIL") + f" {what} {info}")
    if not cond:
        sys.exit(1)


class HP0:
    """The port's other side. `refuse`: addresses answered with an error; `reads`: transactions it has at once at most;
    `ready`: how often it takes what is offered."""
    def __init__(self, port, words, seed, latency=(20, 60), refuse=(), reads=1000, ready=0.7):
        self.reads, self.ready = reads, ready
        self.lengths, self.clocks = [], 0
        self.port, self.words, self.rand, self.latency, self.refuse = port, words, random.Random(seed), latency, refuse
        self.bytes = port.data_width // 8
        self.most = 0     # reads on their way at once

    @passive
    def serve(self):
        p, rand = self.port, self.rand
        reads, addresses, data, writes, t = [], [], [], [], 0

        def request(channel):
            fields = (yield channel.size), (yield channel.burst)
            n = self.bytes
            assert fields == (n.bit_length() - 1, 1), fields
            address, words = (yield channel.addr), (yield channel.len) + 1
            assert words <= 16 and address // 4096 == (address + n * words - 1) // 4096, (address, words)
            return address, words

        offered = None

        while True:
            for ready in (p.aw.ready, p.w.ready):
                yield ready.eq(rand.random() < self.ready)
            yield p.ar.ready.eq(rand.random() < self.ready and sum(last for _, _, last, _ in reads) < self.reads)
            r, b = bool(reads) and reads[0][0] <= t, bool(writes) and writes[0][0] <= t
            yield p.r.valid.eq(r)
            if r:
                yield p.r.data.eq(sum(self.words.get(reads[0][1] + b, 0) << 8 * b for b in range(0, self.bytes, 4)))
                yield p.r.resp.eq(2 if reads[0][1] in self.refuse else 0)
                yield p.r.last.eq(reads[0][2])
                yield p.r.id.eq(reads[0][3])
            self.most = max(self.most, len(reads))
            yield p.b.valid.eq(b)
            if b:
                yield p.b.resp.eq(2 if writes[0][1] in self.refuse else 0)
                yield p.b.id.eq(writes[0][3])
            yield
            if (yield p.ar.valid):
                address, n = yield from request(p.ar)
                assert offered in (None, (address, n)), "an address changed while it was offered"
                offered = (address, n)
                if (yield p.ar.ready):
                    offered = None
                    at = t + rand.randint(*self.latency)
                    whose = yield p.ar.id
                    reads += [(at, address + self.bytes * k, k == n - 1, whose) for k in range(n)]
                    self.lengths.append(n)
            else:
                assert offered is None, "an address withdrawn"
            if (yield p.aw.valid) and (yield p.aw.ready):
                address, n = yield from request(p.aw)
                assert n == 1 and (yield p.aw.cache) == 0b0010
                addresses.append((address, (yield p.aw.id)))
            if (yield p.w.valid) and (yield p.w.ready):
                assert (yield p.w.last)
                data.append(((yield p.w.data), (yield p.w.strb)))
            if r and (yield p.r.ready):
                reads.pop(0)
            if b and (yield p.b.ready):
                _, address, (word, strobes), _ = writes.pop(0)
                for w in range(self.bytes // 4):
                    bits = sum(0xFF << 8 * b for b in range(4) if strobes >> 4 * w + b & 1)
                    if bits:
                        self.words[address + 4 * w] = self.words.get(address + 4 * w, 0) & ~bits | word >> 32 * w & bits
            while addresses and data:
                address, whose = addresses.pop(0)
                writes.append((t + rand.randint(*self.latency), address, data.pop(0), whose))
            t += 1


def simulate(dut, models, processes):
    """`models` (HP0) and `processes`: a model of 32 bits in the circuits' clock, a wider one at twice that (hp0.DoubledPort), not in step."""
    at = {"sys": list(processes), "fast": []}
    for m in models:
        at["sys" if m.bytes == DATA_WIDTH // 8 else "fast"].append(m.serve())
    if at["fast"]:
        dut.clock_domains.cd_fast = ClockDomain()
    run_simulation(dut, at, clocks={"sys": (10, 3), "fast": 5})
