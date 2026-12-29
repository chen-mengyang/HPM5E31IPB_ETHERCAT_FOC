# Copyright (c) 2021-2024,2026 HPMicro
# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.13)
set(CONFIG_MOTORCTRL_V2 1)
set(CONFIG_HPM_ADC_V2 1)

set(RV_ABI "ilp32f")
set(RV_ARCH "rv32imafc")

find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})
project(bldc_foc)
sdk_compile_definitions(-DCONFIG_MCL_HAS_EXTRA_CONFIG="mcl_app_config.h")
# PC09/PC08 use a timer-driven console. Never write diagnostics to an uninitialized UART2.
sdk_compile_definitions(-DCONFIG_NDEBUG_CONSOLE=1)
sdk_inc(src)
sdk_app_src(src/bldc_foc.c src/mt6816.c src/console.c)
generate_ide_projects()
