"""The block package EHLS.KR260.USB: a bulk IN endpoint of a device on the processor's own USB ports, into a pipeline.

Linux has set up the controller (xHCI) and the device, and gives the endpoint away (/dev/ehls_usb of the board's
kernel): the engine here queues the transfers in the endpoint's ring in memory, rings the controller's doorbell, sees in the
event ring that one is over, and hands its bytes on. A buffer is queued again only once the pipeline has taken all of it, so a slow
one makes the device wait and nothing is dropped. All of it goes by S_AXI_HP0, which reaches the controller's registers too."""
from litedram.frontend.dma import LiteDRAMDMAReader
from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSR, CSRStatus, CSRStorage
from migen import FSM, Array, Cat, Constant, If, NextState, NextValue, Signal

LINK, TRANSFER_EVENT, NORMAL = 6, 32, 1            # types of a TRB (xHCI 1.2, table 6-91)
SUCCESS, SHORT_PACKET = 1, 13                      # completion codes
ON_COMPLETION, ON_SHORT = 1 << 5, 1 << 2           # an event at the end, also when the device sends less
HANDLER_BUSY = 1 << 3                              # in the event ring's dequeue pointer: written 1 clears it
POLL = 64                                          # clocks between two looks at the event ring


class BulkIn(LiteXModule):
    """The engine. `read`, `write`: native ports of the bridge (hp0.NativeToAXI). `source`: the bytes; without `taking` they are
    dropped. A TRB is four words, a ring's segment a page of memory; the CPU's registers are Linux's answers as they are
    (ehls_usb.h), written while it does not run."""
    def __init__(self, read, write, poll=POLL):
        self.source = source = stream.Endpoint([("data", 8)])
        self.taking = Signal()

        def setting(name, bits, text):
            r = CSRStorage(bits, name=name, description=text)
            setattr(self, name, r)
            return r.storage

        high = read.address_width + 2 - 32
        address = lambda name, text: Cat(setting(name, 32, text), setting(f"{name}_high", high, "Its bits 32 up."))[2:]
        transfers_at = address("transfer_ring", "The transfer ring's first TRB.")
        events_at = address("event_ring", "The event ring.")
        buffer_at = address("buffer", "The buffers, one after the other.")
        doorbell = setting("doorbell", 32, "The controller's doorbell register for the device.")
        interrupter = setting("interrupter", 32, "The registers of the event ring's interrupter.")
        doorbell_value = setting("doorbell_value", 32, "What to write to the doorbell.")
        target = setting("interrupter_number", 10, "The transfers' interrupter.")
        event_trbs = setting("event_trbs", 16, "TRBs of the event ring.")
        buffers = setting("buffers", 9, "How many buffers, 2 at least.")
        size = setting("buffer_size", 17, "Bytes of one, a power of two, 4 KiB to 64 KiB.")
        # written 1: start, 0: stop; read: 1 until the engine has stopped and makes no access any more
        self.run = run = CSR(1, name="run")
        self.error = CSRStatus(8, description="The controller's completion code of the transfer that ended the stream; 0: none.")
        self.transfers = CSRStatus(32, description="Transfers handed on since the start.")

        # reading: a word at a time for the rings, a buffer in a row
        self.reader = reader = LiteDRAMDMAReader(read, fifo_depth=getattr(read, "reads", 16))
        word = reader.source
        asked = Signal()
        # writing: one word, over when it is in memory (or the controller has it)
        w_address, w_data, w_go, w_cmd, w_word, written = Signal(write.address_width), Signal(32), Signal(), Signal(), Signal(), Signal()
        self.comb += [
            write.cmd.valid.eq(w_cmd), write.cmd.we.eq(1), write.cmd.addr.eq(w_address), write.cmd.last.eq(1),
            write.wdata.valid.eq(w_word), write.wdata.data.eq(w_data), write.wdata.we.eq(0xF),
            written.eq(write.written),
        ]
        self.sync += [
            If(write.cmd.ready, w_cmd.eq(0)), If(write.wdata.ready, w_word.eq(0)),
            If(w_go, w_cmd.eq(1), w_word.eq(1)),
        ]

        segment, index, cycle = Signal.like(transfers_at), Signal(8), Signal()       # the next free TRB
        event, event_cycle = Signal(16), Signal()                                    # the next event
        filling, new, old = Signal(9), Signal(8), Signal(8)          # buffers to queue; the next one to queue, the oldest queued
        control, link, link_high = Signal(32), Signal(32), Signal(32)
        stopping, wait = Signal(), Signal(max=poll)
        words, left = Signal(15), Signal(17)                         # of the buffer handed on: words to ask for, bytes to give
        lane = Signal(2)
        first_word = lambda n: buffer_at + (n * size)[2:]            # (size is a power of two: Vivado makes a DSP or less of it)
        fetch = Signal.like(buffer_at)

        self.fsm = fsm = FSM(reset_state="IDLE")

        def get(state, at, then, *got):
            """A state that reads the word at `at`."""
            fsm.act(state,
                reader.sink.address.eq(at), reader.sink.valid.eq(~asked),
                If(reader.sink.valid & reader.sink.ready, NextValue(asked, 1)),
                word.ready.eq(1),
                If(word.valid, NextValue(asked, 0), *got, NextState(then)))

        def put(state, at, value, then, *done):
            """Two states that write a word and wait until it is there."""
            fsm.act(state, w_go.eq(1), NextValue(w_address, at), NextValue(w_data, value), NextState(state + "-WAIT"))
            fsm.act(state + "-WAIT", If(written, *done, NextState(then)))

        trb = Cat(Constant(0, 2), index) + segment
        pointer = Signal(64)
        self.comb += pointer.eq(Cat(Constant(0, 2), first_word(new)))
        next_buffer = lambda n: If(n == buffers - 1, NextValue(n, 0)).Else(NextValue(n, n + 1))

        self.sync += If(fsm.ongoing("IDLE"), stopping.eq(0)).Elif(run.wr_stb & ~run.wr_data, stopping.eq(1))
        self.comb += run.rd_data.eq(~fsm.ongoing("IDLE"))
        fsm.act("IDLE",
            If(run.wr_stb & run.wr_data,
                NextValue(segment, transfers_at), NextValue(index, 0), NextValue(cycle, 1),
                NextValue(event, 0), NextValue(event_cycle, 1),
                NextValue(filling, buffers), NextValue(new, 0), NextValue(old, 0),
                NextValue(self.error.status, 0), NextValue(self.transfers.status, 0),
                NextState("RING")))

        # a buffer into the ring; a link leads to the ring's next segment, and to the other cycle bit at its end
        get("RING", trb + 3, "RING-IS", NextValue(control, word.data))
        fsm.act("RING-IS", If(control[10:16] == LINK, NextState("LINK-LOW")).Else(NextState("QUEUE-LOW")))
        get("LINK-LOW", trb, "LINK-HIGH", NextValue(link, word.data))
        get("LINK-HIGH", trb + 1, "LINK-PASS", NextValue(link_high, word.data))
        put("LINK-PASS", trb + 3, Cat(cycle, control[1:]), "RING",
            NextValue(segment, Cat(link, link_high)[2:]), NextValue(index, 0), If(control[1], NextValue(cycle, ~cycle)))
        put("QUEUE-LOW", trb, pointer[:32], "QUEUE-HIGH")
        put("QUEUE-HIGH", trb + 1, pointer[32:], "QUEUE-STATUS")
        put("QUEUE-STATUS", trb + 2, Cat(size, Constant(0, 5), target), "QUEUE-CONTROL")
        # the cycle bit last: the TRB is the controller's from then on
        put("QUEUE-CONTROL", trb + 3, Cat(cycle, Constant((ON_COMPLETION | ON_SHORT | NORMAL << 10) >> 1, 31)), "QUEUED",
            NextValue(index, index + 1), next_buffer(new), NextValue(filling, filling - 1))
        fsm.act("QUEUED", If(filling != 0, NextState("RING")).Else(NextState("DOORBELL")))
        put("DOORBELL", doorbell[2:], doorbell_value, "POLL", NextValue(wait, 0))

        # the oldest event
        at_event = Cat(Constant(0, 2), event) + events_at
        fsm.act("POLL",
            NextValue(wait, wait + 1),
            If(stopping, NextState("IDLE")).Elif(wait == poll - 1, NextValue(wait, 0), NextState("EVENT")))
        get("EVENT", at_event + 3, "EVENT-IS", NextValue(control, word.data))
        fsm.act("EVENT-IS", If(control[0] == event_cycle, NextState("EVENT-STATUS")).Else(NextState("POLL")))
        code = word.data[24:]
        get("EVENT-STATUS", at_event + 2, "EVENT-TAKEN",
            NextValue(left, 0),
            If(control[10:16] == TRANSFER_EVENT,
                If((code == SUCCESS) | (code == SHORT_PACKET), NextValue(left, size - word.data[:17]), NextValue(filling, 1),
                ).Else(NextValue(self.error.status, code))),
            If(event == event_trbs - 1, NextValue(event, 0), NextValue(event_cycle, ~event_cycle)).Else(NextValue(event, event + 1)))
        put("EVENT-TAKEN", interrupter[2:] + 6, Cat(Constant(HANDLER_BUSY, 4), at_event[2:30]), "EVENT-TAKEN-HIGH")
        put("EVENT-TAKEN-HIGH", interrupter[2:] + 7, at_event[30:], "HAND-ON",
            NextValue(fetch, first_word(old)), NextValue(words, (left + 3)[2:]), NextValue(lane, 0))

        # its bytes; a stop drops what the pipeline has not taken
        fsm.act("HAND-ON",
            reader.sink.address.eq(fetch), reader.sink.valid.eq(words != 0),
            If(reader.sink.valid & reader.sink.ready, NextValue(fetch, fetch + 1), NextValue(words, words - 1)),
            source.valid.eq(word.valid & (left != 0) & self.taking & ~stopping),
            If(word.valid & (left != 0) & (source.ready | ~self.taking | stopping),
                NextValue(left, left - 1), NextValue(lane, lane + 1),
                word.ready.eq((lane == 3) | (left == 1))),
            If(left == 0,
                If(self.error.status != 0, NextState("FAILED"))
                .Elif(filling != 0, next_buffer(old), NextValue(self.transfers.status, self.transfers.status + 1), NextState("RING"))
                .Else(NextState("POLL"))))
        self.comb += source.data.eq(Array(word.data[8 * i:8 * i + 8] for i in range(4))[lane])
        # nothing more comes of this endpoint: the software takes it back
        fsm.act("FAILED", If(stopping, NextState("IDLE")))


class Source(LiteXModule):
    """usb_bulk_in(): the engine's bytes, one a word, in the pipeline that asks for them; while it is stopped they are dropped."""
    def __init__(self, soc, enable):
        self.source_width = 8
        self.source = stream.Endpoint([("data", 32)])
        self.comb += [soc.kr260_usb.source.connect(self.source), soc.kr260_usb.taking.eq(enable)]


BLOCKS = {"usb_bulk_in": Source}


def add_to_soc(soc):
    ports = [soc.sdram.crossbar.get_port(mode=mode) for mode in ("read", "write")]
    soc.kr260_usb = BulkIn(*ports)
