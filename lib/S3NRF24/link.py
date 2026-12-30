# SPDX-License-Identifier: MIT
# Linker options of the firmware: the check that the program stays out of the radio's memory banks, the vendor's PHY library, and the
# functions that nrf_share.c and nrf_share_bt.c stand in front of.
import os
Import("env")
here = env.Dir(".").srcnode().get_abspath() if not os.path.exists("s3_radio.ld") else os.getcwd()
DefaultEnvironment().Append(
    LINKFLAGS=["-Wl,-T," + os.path.join(here, "s3_radio.ld"), "-Wl,--wrap=esp_phy_enable", "-Wl,--wrap=esp_phy_disable",
               "-Wl,--wrap=esp_bt_controller_init"],
    LIBS=["phy"],
)
