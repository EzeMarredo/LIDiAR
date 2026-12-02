cmake_minimum_required(VERSION 3.16)
# Red WiFi: sdkconfig.defaults trae la red LIDIAR sin clave (está en git); la
# clave la pone red/configurar_placas.sh en sdkconfig.defaults.local (.gitignore).
# Los defaults solo se aplican al generar sdkconfig: si ya existe, el script
# también lo actualiza a él.
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.local")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.local")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32_main)
