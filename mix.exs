defmodule EHLSKR260.MixProject do
  use Mix.Project

  def project do
    [
      app: :ehls_kr260,
      version: "0.1.0-dev",
      elixir: "~> 1.18",
      deps: deps(),
      description: "Elixir HLS's target for the AMD KR260 with Nerves: the SoC in the FPGA, Vivado and the overlay",
      package: [
        licenses: ["Apache-2.0"],
        links: %{"GitHub" => "https://github.com/elixir-hls/ehls_kr260"},
        files: ~w(lib gateware board_gpio.json mix.exs README.md LICENSE),
        exclude_patterns: [~r/__pycache__/, ~r/\.pyc$/]
      ]
    ]
  end

  def application, do: []

  defp deps do
    [
      # ELIXIR_HLS, EHLS_NERVES: working copies
      if(path = System.get_env("ELIXIR_HLS"),
        do: {:elixir_hls, path: path},
        else: {:elixir_hls, git: "https://github.com/elixir-hls/elixir-hls-dev.git", branch: "main"}
      ),
      if(path = System.get_env("EHLS_NERVES"),
        do: {:ehls_nerves, path: path},
        else: {:ehls_nerves, git: "https://github.com/elixir-hls/ehls_nerves.git", branch: "main"}
      )
    ]
  end
end
