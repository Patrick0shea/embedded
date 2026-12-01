{
  description = "CS4447 ESP32 dev environment";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-25.11";
    nixpkgs-esp-dev.url = "github:mirrexagon/nixpkgs-esp-dev";
    nixpkgs-esp-dev.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { self, nixpkgs, nixpkgs-esp-dev, ... }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" "x86_64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system:
        f (import nixpkgs {
          inherit system;
          overlays = [ nixpkgs-esp-dev.overlays.default ];
          config.permittedInsecurePackages = [ "python3.13-ecdsa-0.19.1" ]; # esptool dep; adjust to whatever nix complains about
        }));
    in {
      devShells = forAll (pkgs: {
        default = pkgs.mkShell {
          packages = with pkgs; [
            # ESP-IDF pinned to 6.1.1 to match the toolchain used elsewhere.
            # tools.nix fetches the Xtensa/clang toolchains straight from this
            # tag's tools/tools.json, so they track the version automatically.
            (esp-idf-full.override {
              rev = "v6.1.1";
              sha256 = "sha256-TpTA8UIAo3aWSkRosozrOepQF6lka2x5/z8NfnHF8Rc=";
            })
            qemu-esp32         # `idf.py qemu` support, so no separate ~/esp install needed
            clang-tools        # clangd for Emacs LSP
            minicom
            git
          ];
          shellHook = ''
            echo "ESP-IDF $(idf.py --version 2>/dev/null)"
          '';
        };
      });
    };
}
