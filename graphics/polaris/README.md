# PectinPolaris (Windfall)

The AMD Polaris driver (RX 460, RX 580) lives in the [Windfall](https://github.com/geerlingguy/windfall)
submodule at `windfall/`, shared with Malum on the Ampere Altra. `git submodule update --init windfall`,
then the usual commands build it into `build/`:

```sh
tools/graphics/amdgpu/build.sh        # build/pectin-amdgpu
tools/graphics/amdgpu/aco/build.sh    # build/pectin-aco (with Pectin's compositor kernels)
graphics/polaris/build.sh             # build/polaris-metal/PectinPolaris.bundle, polaris-metal-test
```

The kernel module (windfall/kernel) and Pectin's glue (windfall/hosts/pectin) are compiled into the kext by
kernel/interfaces/build.py. `llama.cpp/pi-round.sh` stays here so the Pi can fetch it from this repository.
