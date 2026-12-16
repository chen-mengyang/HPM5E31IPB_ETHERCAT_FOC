# Copyright (c) 2026 HPMicro
# SPDX-License-Identifier: BSD-3-Clause
#
# hpm5e31mc (B-HM-5E00-24V) board support package.
#
# Board files are intentionally minimal: all pin muxing is applied once by
# init_board_pins() from board_init(), so no per-sample compile definitions
# are required. The board has no ENET0/RGMII/RMII PHY (only ESC0 with two
# JL1111 MII PHYs), so no APP_USE_ENET_* handling is inherited from the EVK.

sdk_compile_definitions_ifdef(BUILD_FOR_SECONDARY_CORE BOARD_RUNNING_CORE=HPM_CORE1)

sdk_inc(.)
sdk_src(pinmux.c)
sdk_src(clock.c)
sdk_src(board.c)
