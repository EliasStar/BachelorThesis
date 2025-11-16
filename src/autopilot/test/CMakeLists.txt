execute_process(
    COMMAND npm install
    COMMAND npm run build
    WORKING_DIRECTORY ${COMPONENT_DIR}
    COMMAND_ERROR_IS_FATAL ANY
)

file(GLOB_RECURSE all_srcs "src/*.cpp")
file(GLOB_RECURSE profiles_converted "profiles_converted/*.cbor")

idf_component_register(
    SRCS ${all_srcs}
    INCLUDE_DIRS "src"
    EMBED_FILES ${profiles_converted}
    REQUIRES autopilot unity
)
