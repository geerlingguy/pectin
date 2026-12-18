# llama.cpp on the RX 460

llama.cpp's Metal backend opens the system default GPU (V3D on Pectin) and
enables its SIMD-group kernels only for Apple7 or Metal 3 family devices.
`ggml-metal-device.patch` (against llama.cpp master, December 2026) adds two
environment variables:

- `GGML_METAL_DEVICE_NAME=<text>`: use the first Metal device whose name
  contains the text, for example `RX 460`.
- `GGML_METAL_SIMDGROUP_REDUCTION=1`: use the kernels that need 32-wide
  `simd_*` operations, which PectinPolaris provides.

```
cd ~/llama.cpp && git apply ~/ggml-metal-device.patch && \
cmake --build build -j4 --target llama-bench llama-simple
sudo ./pectin-amdgpu gfx-init --fw polaris-fw
GGML_METAL_DEVICE_NAME="RX 460" GGML_METAL_SIMDGROUP_REDUCTION=1 GGML_METAL_NO_RESIDENCY=1 \
  ./build/bin/llama-bench -m model.gguf -ngl 99
```

The model, its KV cache and llama.cpp's work buffers must fit in the VRAM
the CPU can reach (about 187 MiB) for now.

## Finding kernels the compiler can't translate yet

`sweep.sh` compiles every ggml Metal kernel on the Mac, with Apple's Metal
compiler and then `pectin-aco --all`, and lists the failures grouped by
reason. It runs nothing on the GPU, so it needs no reboot:

```
graphics/polaris/llama.cpp/sweep.sh PATH/TO/llama.cpp/ggml/src
```
