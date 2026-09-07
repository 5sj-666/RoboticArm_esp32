idf_component_register(SRCS "ble.c" "gatts_demo.c"
                            "twai.c"
                            "utils/throttle.c"
                            "cybergear/decoder.c"
                            "cybergear/encoder.c"
                            "cybergear/simpleCmd.c"
                            "cybergear/quinticCoeffs.c"
                            "test/test_quintic.c"
                    INCLUDE_DIRS "." "cybergear" "test" "utils")

