idf_component_register(SRCS "vqf.cpp" INCLUDE_DIRS ".")
target_compile_definitions(${COMPONENT_LIB} PUBLIC VQF_SINGLE_PRECISION)
