# ehls_kr260

[Elixir HLS](https://github.com/elixir-hls/elixir-hls) on the AMD Kria KR260 with Nerves: circuits written in Elixir run
in the FPGA, the application on the BEAM. This package builds the bitstream (LiteX, Vivado) and what Linux needs to load
it; [ehls_nerves](https://github.com/elixir-hls/ehls_nerves) is the part on the board, and its README says what works.

## Needs

- Vivado 2024.2 (found in `/tools/Xilinx/Vivado`, else `VIVADO=<its directory>`), with `bootgen`; `dtc`; Python 3
- the CIRCT 1.160.0 binaries, `CIRCT_BIN=<directory>`, and Icarus Verilog, as for Elixir HLS itself
- a Nerves system for the KR260 with device tree overlays through configfs and `uio_pdrv_genirq`

`mix ehls.doctor` shows what was found.

## Use

In a Nerves application:

```elixir
# mix.exs
def project, do: [..., erlc_paths: ["build/gen"]]          # hw_kernels.erl, made by mix ehls.build

defp deps, do: [..., {:ehls_kr260, github: "elixir-hls/ehls_kr260"}]
```

```elixir
# config/config.exs
config :elixir_hls, target: :kr260
```

```elixir
defmodule MyApp.Blink do
  use EHLS, blocks: [{EHLS.GPIO, board: [:led0, :led1]}]

  @spec blink(u32, u1) :: {u1, u1}
  def blink(_tick, n) do
    {n, 1 - n}
  end

  definstance blinker do
    ticks(2) |> transform(0, &blink/2) |> pin_out(:led1)
  end
end
```

The FPGA is loaded by a process of the application, before those that use it:

```elixir
children = [{EHLS.Nerves.FPGA, otp_app: :my_app}, MyApp.Worker]    # MyApp.Worker: MyApp.Blink.blinker(:start), ...
Supervisor.start_link(children, strategy: :rest_for_one)
```

```sh
export MIX_TARGET=kr260
mix deps.get
mix ehls.setup      # once per machine: LiteX in a virtual environment in ~/.cache/ehls
mix ehls.build      # the circuits, the bitstream, priv/ehls
mix firmware        # then mix upload or mix burn, as for any Nerves application
```

`mix ehls.build` runs again what a change concerns: a change of Elixir code that leaves the circuits as they are does not
start Vivado. Before the first one the compiler warns that `:hw_kernels` is undefined; that is the module it makes.

A circuit's modules (the files with `use EHLS` of `lib/`, or of the application's `elixirc_paths:`, a library's `lib/` among them) are compiled once more by `mix ehls.build`, by `elixirc`:
they cannot use `Mix` or the application's config at their compile.

Add to the application's `.gitignore`: `/build/` and `/priv/ehls/`.

## The board

| Part (`EHLS.GPIO`, `board:`) | |
|---|---|
| `:led0`, `:led1` | the two user LEDs |

Other pins by LiteX's names of the KR260's connectors, `"pmod1:0"` to `"pmod4:7"` among them (3.3 V).

### USB

A device on the board's own USB ports can stream into a circuit, and take a circuit's bytes: `usb_bulk_in()` and
`usb_bulk_out()` of the block package `EHLS.KR260.USB` are a bulk IN and a bulk OUT endpoint. Linux sets up the port and the
device, the CPU does its control transfers (`EHLS.Nerves.USB`), and the circuit queues the bulk transfers itself, so the
streams do not depend on what the CPU does. While the pipeline is full the device waits, and the pipeline while the device
takes nothing. It needs `/dev/ehls_usb` in the kernel (branch `usb-sideband` of
[nerves_system_kr260](https://github.com/elixir-hls/nerves_system_kr260)). The module's documentation has an example.

The circuits' clock is 100 MHz, the processor's `pl_clk0`; `pl_clk1` is twice that. Their registers are at 0xA0000000, on the port M_AXI_HPM0_FPD.
Their DMA engines reach the processor's memory by the port S_AXI_HP0_FPD (32 bits, 400 MB/s), and what they read and write by its name (`EHLS.Storage`)
goes by S_AXI_HP1_FPD, S_AXI_HP3_FPD, S_AXI_HPC0_FPD and S_AXI_HPC1_FPD (each 128 bits at 200 MHz, 3200 MB/s; to the circuits 256 bits;
the four together 12,200 to 12,500 MB/s in long reads as measured, and 7,400 where the four places are a multiple of 64 KB apart: they are rows of
one bank of the DRAM, and 16 KB more is enough), all past its caches: the lists a circuit reads take turns, so that four `read`s next to each other come at once, and all is
written by HP1.

## Tests

The gateware in simulation, with the Python `mix ehls.setup` made and `ELIXIR_HLS=<directory of elixir-hls>`: `test/sim_hp0.py`, `test/sim_storage.py`, `test/sim_storage_write.py`
(the port to the memory), `test/sim_usb.py` (the USB engine against a model of the controller).
