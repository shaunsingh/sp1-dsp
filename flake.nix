{
  description = "spfw";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in {
      packages = forAll (pkgs: let
        src = pkgs.lib.fileset.toSource {
          root = ./.;
          fileset = pkgs.lib.fileset.unions [
            ./cli/Cargo.toml
            ./cli/Cargo.lock
            ./cli/build.rs
            ./cli/src
            ./cli/lua
            ./dsp/data/presets.def
            ./sp.fnl
          ];
        };
        spcli = pkgs.rustPlatform.buildRustPackage {
          pname = "spcli";
          version = "0.1.0";
          inherit src;
          cargoRoot = "cli";
          cargoLock.lockFile = ./cli/Cargo.lock;
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.udev ];
        };
      in {
        default = spcli;
        inherit spcli;
      });

      apps = forAll (pkgs: let
        app = {
          type = "app";
          program = "${self.packages.${pkgs.stdenv.hostPlatform.system}.spcli}/bin/spcli";
        };
      in {
        default = app;
        spcli = app;
      });

      devShells = forAll (pkgs: {
        default = (pkgs.mkShell.override { stdenv = pkgs.clangStdenv; }) {
          packages = with pkgs; [
            rustc
            cargo
            clippy
            rustfmt
            rust-analyzer
            pkg-config
            llvmPackages.clang-tools
            cmake
            ninja
            dtc
            (python3.withPackages (ps: with ps; [
              numpy
              scipy
              hypothesis
              pyelftools
              west
            ]))
          ] ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.udev ];
        };
      });
    };
}
