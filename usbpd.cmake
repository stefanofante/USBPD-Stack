option(USBPD_ENABLE_FUSB302B "Build the bundled FUSB302B core and adapter" ON)

# Attach the common C++ policy and the NXP backend to an existing firmware target.
# Invoke usbpd_attach(target esp32s3|stm32). The target links the board's HAL and RTOS.
function(usbpd_attach target platform)
    if(NOT platform STREQUAL "esp32s3" AND NOT platform STREQUAL "stm32")
        message(FATAL_ERROR "usbpd_attach supports esp32s3 and stm32. Use PlatformIO for Arduino.")
    endif()

    set(root "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
    string(TOUPPER "${platform}" platform_define)
    file(GLOB sdk_hal CONFIGURE_DEPENDS "${root}/support/src/${platform}/*.c")
    file(GLOB nxp_phy CONFIGURE_DEPENDS "${root}/third_party/nxp_pd/src/ptn5110/*.c")

    target_sources(${target} PRIVATE
        "${root}/src/alternate_mode.cpp" "${root}/src/displayport.cpp" "${root}/src/port.cpp"
        "${root}/src/fusb302.cpp" "${root}/src/fusb302_hal.cpp" "${root}/src/fusb302_modes.cpp"
        "${root}/src/ptn5110.cpp" "${root}/third_party/nxp_pd/src/usb_pd_connect.c"
        "${root}/third_party/nxp_pd/src/usb_pd_interface.c" "${root}/third_party/nxp_pd/src/usb_pd_msg.c"
        "${root}/third_party/nxp_pd/src/usb_pd_policy.c" "${root}/third_party/nxp_pd/src/usb_pd_timer.c"
        "${root}/third_party/nxp_pd/src/phy_interface/usb_pd_i2c.c"
        "${root}/port/src/${platform}/usb_pd_port_${platform}.c"
        ${sdk_hal} ${nxp_phy})
    target_include_directories(${target} PUBLIC
        "${root}/include" "${root}/include/phy_interface" "${root}/include/alt_mode"
        "${root}/support/include" "${root}/port/include" "${root}/third_party/nxp_pd/include")
    target_compile_features(${target} PUBLIC c_std_11 cxx_std_17)
    target_compile_definitions(${target} PUBLIC
        "PD_CONFIG_TARGET_${platform_define}=1" SDK_OS_FREE_RTOS=1 USBPD_PORT_POLLING=1)

    if(USBPD_ENABLE_FUSB302B)
        if(NOT USBPD_FUSB302_CORE_DIR)
            set(USBPD_FUSB302_CORE_DIR "${root}/third_party/fusb302/core")
        endif()
        if(NOT USBPD_FUSB302_CONFIG_DIR)
            set(USBPD_FUSB302_CONFIG_DIR "${root}/third_party/fusb302/config")
        endif()
        if(NOT EXISTS "${USBPD_FUSB302_CORE_DIR}/core.h" OR
           NOT EXISTS "${USBPD_FUSB302_CONFIG_DIR}/vendor_info.h" OR
           NOT EXISTS "${USBPD_FUSB302_CONFIG_DIR}/FSCTypes.h")
            message(FATAL_ERROR "Set USBPD_FUSB302_CORE_DIR and USBPD_FUSB302_CONFIG_DIR to a compatible local FUSB302B core and board config.")
        endif()
        set(core "${USBPD_FUSB302_CORE_DIR}")
        file(GLOB fusb_core CONFIGURE_DEPENDS "${core}/*.c" "${core}/modules/*.c" "${core}/vdm/*.c")
        target_sources(${target} PRIVATE ${fusb_core})
        target_include_directories(${target} PUBLIC
            "${USBPD_FUSB302_CONFIG_DIR}" "${core}" "${core}/modules" "${core}/vdm")
        target_compile_definitions(${target} PUBLIC USBPD_ENABLE_FUSB302B=1
            USBPD_PORTABLE_FUSB_HAL=1 FSC_HAVE_SNK FSC_HAVE_VDM PLATFORM_NONE=1
            TICK_SCALE_TO_MS=1 NUM_PORTS=1)
    endif()
endfunction()
