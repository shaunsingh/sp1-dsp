{
  description = "spfw: unified firmware, dsp, and host cli toolchain for sp-1";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
  inputs.mold-src = {
    url = "github:rui314/mold/331ac663668dc0b1f4949403854613b9b1913025";
    flake = false;
  };

  outputs = { self, nixpkgs, mold-src }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in {
      devShells = forAll (pkgs: let
        host = pkgs.stdenv.hostPlatform;
        mold = if host.isLinux then pkgs.mold else pkgs.rustPlatform.buildRustPackage {
          pname = "mold-macho";
          version = "3.0.0-${builtins.substring 0 7 mold-src.rev}";
          src = mold-src;
          cargoLock.lockFile = "${mold-src}/Cargo.lock";
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = [ pkgs.zstd pkgs.zlib ];
          cargoBuildFlags = [ "-p" "mold" ];
          buildNoDefaultFeatures = true;
          buildFeatures = [ (if host.isAarch64 then "macho-arm64" else "macho-x86_64") ];
          doCheck = false;
          postInstall = "ln -s mold $out/bin/ld64.mold";
        };
        hostLinker = if host.isLinux then "mold" else "${mold}/bin/ld64.mold";
      in {
        default = pkgs.mkShell {
          packages = with pkgs; [
            git
            rustc
            cargo
            clippy
            rustfmt
            rust-analyzer
            pkg-config
            gcc
            python3
            python3Packages.numpy
            python3Packages.scipy
            python3Packages.hypothesis
            llvmPackages.clang-unwrapped
            llvmPackages.lld
          ] ++ [ mold ];
          RUST_SRC_PATH = "${pkgs.rustPlatform.rustLibSrc}";
          "CARGO_TARGET_${pkgs.lib.toUpper (builtins.replaceStrings ["-"] ["_"] host.rust.rustcTarget)}_RUSTFLAGS" = "-C link-arg=-fuse-ld=${hostLinker}";
        };
      });
    };
}
