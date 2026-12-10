# STM-2

STM32L452CETx firmware project for the ECEN-435 project. This folder is a checkpoint copied from the local `STM-2` workspace.

Build with the included CMake Debug preset. The `build` directory is generated and is not part of this source snapshot.

## Hardware pin map status

The local source snapshot currently defines camera CS as PA4 and SRAM CS as PB0. The board pin assignment Sid described is camera CS on PB0 and SRAM CS on PA7. These mappings need to be reconciled in CubeMX and the firmware before this checkpoint is considered the hardware-correct version. The CubeMX screenshot alone shows PB0 as a generic output and PA7 unconfigured; it does not prove which external net is connected to each pin.
