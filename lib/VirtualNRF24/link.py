# SPDX-License-Identifier: MIT
# Linker options of the firmware: the functions that VirtualNRF24.cpp stands in front of. The radio itself is S3NRF24's.
Import("env")
wrap = """spiTransferByte spiTransferByteNL spiTransferWord spiTransferShortNL spiTransferLong spiTransferLongNL
spiWriteByte spiWriteByteNL spiWriteWord spiWriteShortNL spiWriteLong spiWriteLongNL
spiWriteNL spiTransferBytes spiTransferBytesNL""".split()
# PlatformIO runs this for every library in lib/, also for one the build leaves out: lib_ignore = VirtualNRF24
if "VirtualNRF24" not in env.GetProjectOption("lib_ignore", []):
    DefaultEnvironment().Append(LINKFLAGS=["-Wl,--wrap=" + f for f in wrap])
