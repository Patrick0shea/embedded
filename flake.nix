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
            esp-idf-full       # toolchain + ESP-IDF + idf.py + esptool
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
