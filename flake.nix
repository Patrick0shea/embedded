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

      # Python packages IDF 6.1 needs that nixpkgs(-esp-dev) lacks or has too
      # old. Versions follow Espressif's espidf.constraints.v6.1.txt
      # (https://dl.espressif.com/dl/esp-idf/espidf.constraints.v6.1.txt);
      # built from PyPI wheels where one exists.
      idf6Py = ps:
        let
          wheel = pname: version: hash: deps: ps.buildPythonPackage {
            inherit pname version;
            format = "wheel";
            src = ps.fetchPypi {
              pname = builtins.replaceStrings [ "-" ] [ "_" ] pname;
              inherit version hash;
              format = "wheel";
              dist = "py3";
              python = "py3";
            };
            dependencies = deps;
          };
        in rec {
          # idf.py needs rich_click.RichHelpFormatter (>=1.9); nixpkgs has 1.8.9.
          rich-click = wheel "rich-click" "1.9.9"
            "sha256-Nl56nQrbQuQeqDKgoS4CxEwHmiZTbe5ogSXrmBT5cnQ="
            (with ps; [ click rich ]);
          esp-pylib = wheel "esp-pylib" "1.2.1"
            "sha256-+wUBdnYgDjjcGCATyZTmLZCI03cIHIhWLhSi9aquZFY="
            (with ps; [ rich click pyserial websockets ] ++ [ rich-click ]);
          esp-idf-sbom = wheel "esp-idf-sbom" "1.5.0"
            "sha256-Gwq3LWEM/WSeicpgE5seWUZGiMRUv/nSmgP3esCGxv8="
            (with ps; [ pyyaml schema license-expression rich pyparsing ] ++ [ esp-pylib ]);
          idf-drivers-gdb = wheel "idf-drivers-gdb" "0.1.1"
            "sha256-qrP7xXv870QzK5UQxLwW7+QNS12x9p9zauOXaQ9T8nM=" [ ];
          idf-component-manager = wheel "idf-component-manager" "3.1.2"
            "sha256-QkSUSTtHth6g92ZtMBinHe7Ld/IRhryLZ2GwtvmOj5A="
            (with ps; [
              psutil rich pyparsing ruamel-yaml requests requests-file
              requests-toolbelt jsonref pydantic pydantic-core
              pydantic-settings pathvalidate truststore
            ] ++ [ rich-click esp-pylib ]);
          # esptool 5.x publishes only an sdist.
          esptool = ps.buildPythonPackage rec {
            pname = "esptool";
            version = "5.3.0";
            pyproject = true;
            src = ps.fetchPypi {
              inherit pname version;
              hash = "sha256-Cgd8s+6OYOIjiCwGq32umzaGgWwlR5BNdHKkLmKE594=";
            };
            build-system = [ ps.setuptools ];
            dependencies = with ps; [
              bitstring cryptography pyserial reedsolo pyyaml intelhex click
            ] ++ [ rich-click esp-pylib ];
            pythonRelaxDeps = true;
            doCheck = false;
          };
          esp-coredump = wheel "esp-coredump" "1.18.1"
            "sha256-qKCioP6syJ9JXl7gqVuReACHGb3/htnbJ8gY7QyG3TM="
            (with ps; [ construct pygdbmi click rich ] ++ [ esptool esp-pylib rich-click ]);
          esp-idf-kconfig = wheel "esp-idf-kconfig" "3.14.0"
            "sha256-FhOt+Abyq2PHeO6wq6ehski1B8sR3/mZg96ySLKxKnQ="
            (with ps; [ pyparsing textual ] ++ [ esp-pylib ]);
          esp-idf-panic-decoder = wheel "esp-idf-panic-decoder" "1.5.0"
            "sha256-xxGrr7me/cND4ZxFtkFrFKhj++KRFfr6gmTO+quFuOo="
            (with ps; [ pyelftools pyparsing ]);
          esp-idf-monitor = wheel "esp-idf-monitor" "1.11.0"
            "sha256-EZhA1cUVwd6MSxPEBZWu8O6Hln2kQbFcZaeiJMcKmj0="
            (with ps; [ pyserial pyelftools rich ]
              ++ [ esp-coredump esp-idf-panic-decoder esp-pylib rich-click ]);
          esp-idf-size = wheel "esp-idf-size" "2.3.2"
            "sha256-3Tlde6omk7wLYJKlC/Ta3zGgqKjwkgxto9zebHWyqe8="
            (with ps; [ pyyaml rich ] ++ [ rich-click esp-pylib ]);
          pyclang = wheel "pyclang" "0.7.0"
            "sha256-oZ0zOrAqsN9Ibin6v5YbjjdI2LU0PYFwdk5J8RS7g5M="
            (with ps; [ rich ] ++ [ esp-pylib ]);
        };
    in {
      devShells = forAll (pkgs: {
        default = let
          # Emacs/clangd wrapper. nixpkgs' clang-tools `clangd` is itself a
          # wrapper that exports CPATH with the *host* glibc include dir (from
          # the clang cc-wrapper's libc-cflags) ahead of everything else. CPATH
          # is searched like -I, i.e. before the Xtensa newlib headers that the
          # ESP-IDF compile_commands.json points at, so <stdio.h> & friends
          # resolve to glibc and clangd drowns main/main.c in bogus errors
          # ('gnu/stubs-32.h' not found, unknown type 'bool', ...).
          #
          # Fix: prepend the cross toolchain's own include dirs to CPATH so the
          # picolibc/newlib headers win; the trailing glibc entry is then
          # harmlessly shadowed. Paths are queried from the compiler at launch,
          # so they follow toolchain-version bumps automatically. Scoped to
          # clangd (not the shell) so it can't perturb host compiles in a build.
          # Pair with the committed .clangd (sets --target=xtensa-esp-elf and
          # strips GCC-only flags clang rejects).
          clangd = pkgs.writeShellScriptBin "clangd" ''
            gcc="xtensa-esp32-elf-gcc"
            export CPATH="$("$gcc" -print-file-name=include):$("$gcc" -print-file-name=include-fixed):$("$gcc" -print-sysroot)/include''${CPATH:+:$CPATH}"
            exec ${pkgs.clang-tools}/bin/clangd "$@"
          '';
        in pkgs.mkShell {
          packages = with pkgs; [
            # ESP-IDF pinned to 6.1.1 to match the toolchain used elsewhere.
            # tools.nix fetches the Xtensa/clang toolchains straight from this
            # tag's tools/tools.json, so they track the version automatically.
            (esp-idf-full.override {
              rev = "v6.1.1";
              sha256 = "sha256-TpTA8UIAo3aWSkRosozrOepQF6lka2x5/z8NfnHF8Rc=";
              # nixpkgs-esp-dev (as of 2026-01) targets IDF 5.5, so 6.1.1 needs
              # patching in through the callPackage it uses internally:
              #  - tools.nix: v6.1.1's gdb tarballs ship a gdb-3.14 variant
              #    linking libpython3.14, which it neither provides nor ignores.
              #    Swap its python3 (3.13, already on its autoPatchelf ignore
              #    list) for python314 so it resolves.
              #  - python-packages.nix: its Espressif Python tools are 5.x-era
              #    (e.g. idf-component-manager 2.2.2 rejects IDF 6's
              #    `--interface_version 5`); replace them with idf6Py's.
              callPackage = fn: args:
                let fargs = pkgs.lib.functionArgs fn; in
                if fargs ? toolSpecList then
                  pkgs.callPackage fn (args // { python3 = pkgs.python314; })
                else if fargs ? pythonPackages then
                  pkgs.callPackage fn args // {
                    inherit (idf6Py args.pythonPackages)
                      idf-component-manager esptool esp-coredump esp-idf-kconfig
                      esp-idf-monitor esp-idf-size esp-idf-panic-decoder pyclang;
                  }
                else pkgs.callPackage fn args;
              # Packages IDF 6.x's requirements.core.txt added since the
              # 5.x list nixpkgs-esp-dev hardcodes.
              extraPythonPackages = ps: let p = idf6Py ps; in [
                ps.packaging ps.construct
                p.rich-click p.esp-idf-sbom p.idf-drivers-gdb
              ];
            })
            qemu-esp32         # `idf.py qemu` support, so no separate ~/esp install needed
            (lib.hiPrio clangd) # wrapped clangd (CPATH -> Xtensa sysroot); wins over clang-tools' clangd
            clang-tools        # clangd/clang-format/clang-tidy for Emacs LSP
            minicom
            git
          ];
          # Normally set by IDF's export.sh; idf-component-manager 3.x reads it.
          ESP_IDF_VERSION = "6.1";
          shellHook = ''
            echo "ESP-IDF $(idf.py --version 2>/dev/null)"
          '';
        };
      });
    };
}
