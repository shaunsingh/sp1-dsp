{
  description = "spfw: unified firmware, dsp, and host cli for sp-1";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in {
      packages = forAll (pkgs: let
        spcli = pkgs.rustPlatform.buildRustPackage {
          pname = "spcli";
          version = "0.1.0";
          src = ./cli;
          cargoLock.lockFile = ./cli/Cargo.lock;
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.udev ];
          doCheck = false;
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
        default = pkgs.mkShell {
          packages = with pkgs; [
            rustc
            cargo
            clippy
            rustfmt
            rust-analyzer
            pkg-config
            gcc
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
