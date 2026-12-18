# Power management for Polaris (SMU7 DPM)

`gfx-init` turns on the SMC's dynamic power management the way amdgpu does: engine
and memory clock levels with their voltages, the VBIOS fan curve, power and
temperature limits. The code that builds the SMC's tables is Linux v6.18's
powerplay (`drivers/gpu/drm/amd/pm/powerplay`), unmodified. `fetch.sh` downloads
the files listed in `linux-v6.18.sha256` into `build/linux-pm-v6.18`, and
`../build.sh` compiles them.

- `pectin_pm.c`: stands in for amdgpu (device structure, CGS register access,
  ATOM entry points) and runs powerplay's init steps. See its header comment for
  what differs from amdgpu (no AVFS, no PCIe DPM, no display reported).
- `shim/`: the kernel and amdgpu headers powerplay includes, reduced to what it uses.
- `pectin_pm_dump.c`: prints the PowerPlay levels and the DPM table sent to the SMC.
- `stubs_other.c`: symbols for SMU families and features that are not built.
- `pm_sim.c`, `pm_sim_atom.cpp`: an offline run against a VBIOS dump and a fake
  register file, to check table parsing without a card. Build by hand, e.g.
  compile everything `build.sh` compiles for pm plus these two and
  `drivers/pci/atom_bios.cpp`, then run `pm_sim rx460.rom`.

`gfx-init --no-pm` skips power management (the card stays at its boot clocks).
Once DPM runs it stays on until the Pi reboots; a later `gfx-init` sees that and
leaves it alone.
