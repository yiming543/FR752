include("${CMAKE_CURRENT_LIST_DIR}/rule.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/file.cmake")

set(FR752_V07_default_library_list )

set(OUTPUT_SUFFIX elf)
# Handle files with suffix (s|as|asm|AS|ASM|As|aS|Asm), for group default-XC8
if(FR752_V07_default_default_XC8_FILE_TYPE_assemble)
add_library(FR752_V07_default_default_XC8_assemble OBJECT ${FR752_V07_default_default_XC8_FILE_TYPE_assemble})
    FR752_V07_default_default_XC8_assemble_rule(FR752_V07_default_default_XC8_assemble)
    list(APPEND FR752_V07_default_library_list "$<TARGET_OBJECTS:FR752_V07_default_default_XC8_assemble>")

endif()

# Handle files with suffix S, for group default-XC8
if(FR752_V07_default_default_XC8_FILE_TYPE_assemblePreprocess)
add_library(FR752_V07_default_default_XC8_assemblePreprocess OBJECT ${FR752_V07_default_default_XC8_FILE_TYPE_assemblePreprocess})
    FR752_V07_default_default_XC8_assemblePreprocess_rule(FR752_V07_default_default_XC8_assemblePreprocess)
    list(APPEND FR752_V07_default_library_list "$<TARGET_OBJECTS:FR752_V07_default_default_XC8_assemblePreprocess>")

endif()

# Handle files with suffix [cC], for group default-XC8
if(FR752_V07_default_default_XC8_FILE_TYPE_compile)
add_library(FR752_V07_default_default_XC8_compile OBJECT ${FR752_V07_default_default_XC8_FILE_TYPE_compile})
    FR752_V07_default_default_XC8_compile_rule(FR752_V07_default_default_XC8_compile)
    list(APPEND FR752_V07_default_library_list "$<TARGET_OBJECTS:FR752_V07_default_default_XC8_compile>")

endif()

# Handle files with suffix elf, for group default-XC8
if(FR752_V07_default_default_XC8_FILE_TYPE_objcopy_lss)
add_library(FR752_V07_default_default_XC8_objcopy_lss OBJECT ${FR752_V07_default_default_XC8_FILE_TYPE_objcopy_lss})
    FR752_V07_default_default_XC8_objcopy_lss_rule(FR752_V07_default_default_XC8_objcopy_lss)
    list(APPEND FR752_V07_default_library_list "$<TARGET_OBJECTS:FR752_V07_default_default_XC8_objcopy_lss>")

endif()


# Main target for this project
add_executable(FR752_V07_default_image_MQJ1K24Z ${FR752_V07_default_library_list})

set_target_properties(FR752_V07_default_image_MQJ1K24Z PROPERTIES
    OUTPUT_NAME "default"
    SUFFIX ".elf"
    ADDITIONAL_CLEAN_FILES "${output_extensions}"
    RUNTIME_OUTPUT_DIRECTORY "${FR752_V07_default_output_dir}")
target_link_libraries(FR752_V07_default_image_MQJ1K24Z PRIVATE ${FR752_V07_default_default_XC8_FILE_TYPE_link})
# Add the link options from the rule file.
FR752_V07_default_link_rule( FR752_V07_default_image_MQJ1K24Z)


#Add objcopy steps
FR752_V07_default_objcopy_lss_rule(FR752_V07_default_image_MQJ1K24Z)

