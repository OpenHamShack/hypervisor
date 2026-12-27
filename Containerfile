# Development image for icom-hv: the pinned Rust toolchain and nothing the
# host needs to have. The same approach as the companion bare-metal OS, cut
# down to what a hypervisor build needs: no QEMU, no Python test oracles.
FROM docker.io/library/debian:trixie

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        ca-certificates curl make gcc libc6-dev python3 \
    && rm -rf /var/lib/apt/lists/*

ENV RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo PATH=/opt/cargo/bin:$PATH
# Pinned by rust-toolchain.toml; pre-installed so a build needs no network.
# aarch64-unknown-none-softfloat, not -none: EL2 code must never touch the
# FP/SIMD registers, which hold the guest's VFP state while it runs.
ARG RUST_VERSION=1.98.1
RUN curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal \
        --default-toolchain ${RUST_VERSION} \
        --target aarch64-unknown-none-softfloat --component llvm-tools,rustfmt,clippy \
    && ln -s $(ls -d /opt/rustup/toolchains/*/lib/rustlib/*/bin)/llvm-objcopy \
             $(ls -d /opt/rustup/toolchains/*/lib/rustlib/*/bin)/llvm-objdump /usr/local/bin/ \
    && chmod -R a+rwX /opt/rustup /opt/cargo

WORKDIR /src
