idf_component_register(SRCS "main.cpp" REQUIRES driver esp_timer)
include(../../../usbpd.cmake)
usbpd_attach(${COMPONENT_LIB} esp32s3)
