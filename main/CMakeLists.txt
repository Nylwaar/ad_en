idf_component_register(SRCS "ad.c" "main.c"
                    PRIV_REQUIRES esp_adc
                                  econsole
                                  esp_driver_uart
                                  fatfs
                                  esp_driver_usb_serial_jtag
                                  nvs_flash
                                  cmd_system
                                  freertos

                                  
                                  
                    INCLUDE_DIRS ".")
