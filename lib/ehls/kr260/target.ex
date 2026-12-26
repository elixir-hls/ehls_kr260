defmodule EHLS.KR260.Target do
  @moduledoc """
  The AMD Kria KR260 with Nerves as elixir-hls' Mix tasks see it (`EHLS.Target`): `mix ehls.build` makes the circuits of
  the application, for the BEAM on the board (`ehls_nerves`).

  | step | does | runs again when |
  |---|---|---|
  | `kernels` | the circuits, checked in simulation, and `build/gen/hw_kernels.erl` | the application's or the packages' Elixir changed |
  | `soc` | LiteX and Vivado: the bitstream | the circuits' files or the gateware changed |
  | `overlay` | the application's `priv/ehls`: bitstream, device tree overlay, address map | the SoC changed |

  The circuits are those of the directories Mix compiles the application from (`elixirc_paths:`, `lib/` unless given): so also a library's with circuits of
  its own, compiled as a part of the application:

      def project, do: [..., elixirc_paths: ["lib", "deps/my_library/lib"]]
      defp deps, do: [..., {:my_library, "~> 1.0", compile: false, app: false}]

  Those given for one `MIX_ENV` only, `test/support` say, count in that one only.

  Then `mix firmware` and `mix upload`, as for any Nerves application: it takes `priv/ehls`, and `build/gen` once it is in
  its `erlc_paths`. All of them with `MIX_TARGET=kr260`.

  The machine's settings (`EHLS.Machine`): `CIRCT_BIN`; `VIVADO` (Vivado's directory, found as the newest
  `/tools/Xilinx/Vivado/*`, or from `vivado` on `PATH`); `EHLS_KR260_PYTHON` (a Python with LiteX, found where
  `mix ehls.setup` made it).
  """
  @behaviour EHLS.Target

  @me Path.expand("../../..", __DIR__)
  @priv "priv/ehls"
  @base 0xA0000000
  @sys_clk_hz 100_000_000

  @impl true
  def name, do: :kr260

  @impl true
  def backends, do: [device: EHLS.Device.UltraScale, soc: EHLS.SoC.LiteX, runtime: EHLS.Runtime.Nerves]

  @impl true
  def board_gpio, do: Path.join(@me, "board_gpio.json")

  @impl true
  def settings do
    [
      %{key: :vivado, env: "VIVADO", doc: "Vivado's directory (settings64.sh in it)", find: &find_vivado/0},
      %{
        key: :ehls_kr260_python,
        env: "EHLS_KR260_PYTHON",
        doc: "a Python with LiteX (mix ehls.setup makes one)",
        find: fn -> if File.exists?(venv_python()), do: venv_python() end
      }
    ]
  end

  defp find_vivado do
    installed = Path.wildcard("/tools/Xilinx/Vivado/*/settings64.sh") |> Enum.sort() |> List.last()

    cond do
      installed -> Path.dirname(installed)
      exe = System.find_executable("vivado") -> exe |> Path.dirname() |> Path.dirname()
      true -> nil
    end
  end

  # one virtual environment per content of requirements.txt, for every application of the machine
  defp venv do
    vsn = :crypto.hash(:sha256, File.read!(requirements())) |> Base.encode16(case: :lower) |> binary_part(0, 12)
    Path.join([EHLS.Machine.cache_dir(), "ehls_kr260", "litex-#{vsn}"])
  end

  defp venv_python, do: Path.join(venv(), "bin/python3")
  defp requirements, do: Path.join(@me, "gateware/requirements.txt")

  @impl true
  def setup(_project, opts) do
    cond do
      File.exists?(venv_python()) and not Keyword.get(opts, :force, false) ->
        Mix.shell().info("LiteX is set up in #{venv()} (mix ehls.setup --force: again)")

      true ->
        # made beside it and renamed: one that failed half way is not taken for one that works
        new = venv() <> ".new"
        for d <- [new, venv()], do: File.rm_rf!(d)
        File.mkdir_p!(Path.dirname(new))
        EHLS.Build.cmd!("python3", ["-m", "venv", new])
        EHLS.Build.cmd!(Path.join(new, "bin/python3"), ["-m", "pip", "install", "-q", "-r", requirements()])
        File.rename!(new, venv())
        Mix.shell().info("LiteX is set up in #{venv()}")
    end

    :ok
  end

  @impl true
  def steps(project) do
    ehls = EHLS.Project.dep_path(:elixir_hls)
    nerves = EHLS.Project.dep_path(:ehls_nerves)
    blocks = EHLS.Project.blocks(project)
    pkgs = Enum.map(blocks, &EHLS.Project.dep_path/1)
    files = kernel_files(project)
    junk = [~r{/sim_[^/]*$}, ~r{elixirc\.log$}, ~r{__pycache__}, ~r{\.pyc$}]

    [
      %{
        name: :kernels,
        doc: "the circuits, checked in simulation (mix ehls.compile)",
        inputs:
          Enum.map(sources(), &pattern/1) ++
            ["#{ehls}/lib/**/*", "#{ehls}/priv/**/*", "#{nerves}/lib/ehls/runtime/*.ex", board_gpio()] ++
            for(p <- pkgs, do: "#{p}/lib/**/*.ex"),
        exclude: junk,
        values: {files, blocks, EHLS.Backend.env(__MODULE__)},
        outputs: ["build/hw/kernels.json", "build/gen/hw_kernels.erl"],
        needs: [:circt_bin],
        run: fn -> kernels(project, files, pkgs) end
      },
      %{
        name: :soc,
        doc: "the bitstream (LiteX, Vivado)",
        inputs:
          ["build/hw/**/*", "#{@me}/gateware/**/*", "#{ehls}/priv/**/*"] ++ for(p <- pkgs, do: "#{p}/gateware/**/*"),
        exclude: junk,
        values: @sys_clk_hz,
        outputs: ["build/soc/csr.json", "build/soc/gateware/ehls.bit.bin"],
        needs: [:vivado, :ehls_kr260_python],
        run: fn -> soc(project, pkgs) end
      },
      %{
        name: :overlay,
        doc: "#{@priv}: the bitstream, the device tree overlay, the address map",
        inputs: ["build/soc/csr.json", "build/soc/gateware/ehls.bit.bin", "build/hw/packages.json"],
        values: {@base, @sys_clk_hz, overlay(@base, 0, 0)},
        outputs: for(f <- ~w(ehls.bit.bin ehls.dtbo ehls_map.etf), do: Path.join(@priv, f)),
        run: fn -> write_priv(project) end
      }
    ]
  end

  defp kernels(_project, [], _pkgs),
    do: Mix.raise("no circuits: no file of #{Enum.join(sources(), ", ")} has `use EHLS`")

  # in the application's own Mix project: the runtime backend and the application's other modules are found there
  defp kernels(project, files, pkgs) do
    # (a package compiled as a part of the application has its circuits among `files`)
    own = Enum.map(sources(), &Path.expand(&1, project.root))
    with_ = for p <- pkgs, Path.expand("lib", p) not in own, f <- Path.wildcard(Path.join(p, "lib/*.ex")), arg <- ["--with", f], do: arg

    EHLS.Build.cmd!("mix", ["ehls.compile", "--out", project.build] ++ with_ ++ files,
      cd: project.root,
      env:
        EHLS.Machine.env(project) ++
          EHLS.Backend.env(__MODULE__) ++ [{"EHLS_BOARD_GPIO", board_gpio()}]
    )
  end

  defp soc(project, pkgs) do
    out = Path.join(project.build, "soc")
    python = EHLS.Machine.get(project, :ehls_kr260_python)
    settings = Path.join(EHLS.Machine.get(project, :vivado), "settings64.sh")
    File.rm_rf!(out)

    env = [
      {"ELIXIR_HLS", EHLS.Project.dep_path(:elixir_hls)},
      {"EHLS_BLOCKS", Enum.join(pkgs, ":")},
      {"SYS_CLK_HZ", to_string(@sys_clk_hz)}
    ]

    build = ~S(source "$1" && exec "$2" "$3" "$4" "$5")

    args = [
      "-c",
      build,
      "bash",
      settings,
      python,
      Path.join(@me, "gateware/soc.py"),
      Path.join(project.build, "hw"),
      out
    ]

    EHLS.Build.cmd!("bash", args, cd: project.root, env: env)
    EHLS.Build.cmd!(python, [Path.join(@me, "gateware/check_build.py"), out], cd: project.root)
  end

  defp write_priv(project) do
    soc = Path.join(project.build, "soc")
    priv = Path.join(project.root, @priv)
    File.mkdir_p!(priv)
    json = fn path -> path |> File.read!() |> JSON.decode!() end

    map =
      EHLS.Nerves.Map.build(
        json.(Path.join(soc, "csr.json")),
        json.(Path.join(project.build, "hw/packages.json")),
        @base,
        @sys_clk_hz
      )

    dtso = Path.join(soc, "ehls.dtso")
    File.write!(dtso, overlay(@base, map.size, map.interrupt))
    dtbo = Path.join(priv, "ehls.dtbo")
    EHLS.Build.cmd!("dtc", ["-@", "-q", "-I", "dts", "-O", "dtb", "-o", dtbo, dtso])
    File.cp!(Path.join(soc, "gateware/ehls.bit.bin"), Path.join(priv, "ehls.bit.bin"))
    EHLS.Nerves.Map.write!(map, Path.join(priv, "ehls_map.etf"))
  end

  @doc false
  # Linux loads the bitstream (firmware-name), then what its FSBL would have set for this design: the ports' widths
  # (4, 5: S_AXI_HP0_FPD, reading and writing, 32 bits; 0 to 3: S_AXI_HPC0_FPD and HPC1, 6, 7: HP1, 10, 11: HP3, 128 each; 14: M_AXI_HPM0_FPD, 32), the PL's
  # resets released, pl_clk0 at the SoC's clock and pl_clk1, that of the ports of 128 bits, at twice that; then the registers as a uio device, with the circuits' interrupt (its number among the SoC's; nil: none)
  def overlay(base, size, interrupt) do
    at = Integer.to_string(base, 16) |> String.downcase()
    # pl_ps_irq0 and pl_ps_irq1, 8 lines each, are the GIC's shared interrupts 89 on and 104 on; 4: a high level
    interrupts =
      if interrupt do
        spi = if interrupt < 8, do: 89 + interrupt, else: 104 + interrupt - 8
        "\n\t\tinterrupt-parent = <&gic>;\n\t\tinterrupts = <0 #{spi} 4>;"
      end

    """
    /dts-v1/;
    /plugin/;

    &fpga_full {
    	firmware-name = "ehls.bit.bin";
    	#address-cells = <2>;
    	#size-cells = <2>;

    	ehls_afi: afi {
    		compatible = "xlnx,afi-fpga";
    		config-afi = <0 0>, <1 0>, <2 0>, <3 0>, <4 2>, <5 2>, <6 0>, <7 0>, <10 0>, <11 0>, <14 0x800>;
    		resets = <&zynqmp_reset 116>;
    	};

    	ehls_clk: clocking {
    		compatible = "xlnx,fclk";
    		clocks = <&zynqmp_clk 71>;
    		assigned-clocks = <&zynqmp_clk 71>;
    		assigned-clock-rates = <#{@sys_clk_hz}>;
    	};

    	ehls_fast_clk: clocking-fast {
    		compatible = "xlnx,fclk";
    		clocks = <&zynqmp_clk 72>;
    		assigned-clocks = <&zynqmp_clk 72>;
    		assigned-clock-rates = <#{2 * @sys_clk_hz}>;
    	};

    	ehls: ehls@#{at} {
    		compatible = "generic-uio";
    		reg = <0x0 0x#{at} 0x0 0x#{Integer.to_string(size, 16)}>;#{interrupts}
    	};
    };
    """
  end

  # what Mix compiles the application from: directories, or single files
  defp sources, do: Mix.Project.config()[:elixirc_paths]
  defp pattern(path), do: if(File.regular?(path), do: path, else: "#{path}/**/*.ex")

  # the files with `use EHLS` only: a Nerves application's others ask Mix for the target as they are compiled, which
  # elixirc cannot answer
  defp kernel_files(project) do
    for path <- sources(),
        f <- path |> Path.expand(project.root) |> pattern() |> Path.wildcard() |> Enum.sort(),
        File.read!(f) =~ ~r/^\s*use EHLS\b/m,
        uniq: true,
        do: Path.relative_to(f, project.root)
  end
end
