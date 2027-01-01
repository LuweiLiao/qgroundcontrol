# ============================================================================
# MAVLink Module
# MAVLink protocol implementation and communication handling
# ============================================================================

target_sources(
    ${CMAKE_PROJECT_NAME}
    PRIVATE ImageProtocolManager.cc
            ImageProtocolManager.h
            MAVLinkFTP.cc
            MAVLinkFTP.h
            MAVLinkLib.h
            MAVLinkMessageType.h
            MAVLinkStreamConfig.cc
            MAVLinkStreamConfig.h
            QGCMAVLink.cc
            QGCMAVLink.h
            QGCMAVLinkTypes.h
            StatusTextHandler.cc
            StatusTextHandler.h
            SysStatusSensorInfo.cc
            SysStatusSensorInfo.h
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# ============================================================================
# MAVLink Protocol Library Integration
# ============================================================================

message(STATUS "QGC: Building MAVLink")

CPMAddPackage(
    NAME mavlink
    GIT_REPOSITORY ${QGC_MAVLINK_GIT_REPO}
    GIT_TAG ${QGC_MAVLINK_GIT_TAG}
    EXCLUDE_FROM_ALL YES
    OPTIONS
        "MAVLINK_DIALECT ${QGC_MAVLINK_DIALECT}"
        "MAVLINK_VERSION ${QGC_MAVLINK_VERSION}"
    # mavgen embeds Python's salted hash() in MAVLINK_*_XML_HASH, making the
    # generated headers differ on every run; pin PYTHONHASHSEED for
    # deterministic output (keeps moccache/ccache effective).
    PATCHES mavlink-deterministic-mavgen.patch
)

qgc_require_cpm_added(mavlink)

# Sync proprietary M22 MAVLink dialect (IDs 52200-52299) into mavlink XML definitions.
# configure_file registers src/MAVLink/m22.xml as a CMake configure dependency so incremental
# `cmake --build` automatically re-syncs and regenerates headers whenever m22.xml changes (W3-04).
set(_M22_XML_SRC "${CMAKE_CURRENT_SOURCE_DIR}/m22.xml")
set(_M22_XML_DST "${mavlink_SOURCE_DIR}/message_definitions/v1.0/m22.xml")
set(_M22_APM_XML "${mavlink_SOURCE_DIR}/message_definitions/v1.0/ardupilotmega.xml")
set(_M22_DIALECT_XML "${mavlink_SOURCE_DIR}/message_definitions/v1.0/${QGC_MAVLINK_DIALECT}.xml")
set(_M22_STAMP_FILE "${CMAKE_CURRENT_BINARY_DIR}/m22_xml.sha256")
if (NOT EXISTS "${_M22_XML_SRC}")
    message(FATAL_ERROR "M22 proprietary MAVLink XML missing: ${_M22_XML_SRC}")
endif()
file(SHA256 "${_M22_XML_SRC}" _M22_SRC_HASH)
set(_M22_PREV_HASH "")
if (EXISTS "${_M22_STAMP_FILE}")
    file(READ "${_M22_STAMP_FILE}" _M22_PREV_HASH)
    string(STRIP "${_M22_PREV_HASH}" _M22_PREV_HASH)
endif()
set(_M22_XML_CHANGED FALSE)
if (NOT EXISTS "${_M22_XML_DST}" OR NOT _M22_SRC_HASH STREQUAL _M22_PREV_HASH)
    set(_M22_XML_CHANGED TRUE)
endif()
configure_file("${_M22_XML_SRC}" "${_M22_XML_DST}" COPYONLY)
if (NOT EXISTS "${_M22_APM_XML}")
    message(FATAL_ERROR "M22 MAVLink injection failed: missing ${_M22_APM_XML}")
endif()
file(READ "${_M22_APM_XML}" _M22_APM_CONTENT)
string(FIND "${_M22_APM_CONTENT}" "<include>m22.xml</include>" _M22_INC_POS)
if (_M22_INC_POS EQUAL -1)
    string(FIND "${_M22_APM_CONTENT}" "  <include>csAirLink.xml</include>" _M22_ANCHOR_POS)
    if (_M22_ANCHOR_POS EQUAL -1)
        message(FATAL_ERROR "M22 MAVLink injection failed: csAirLink.xml anchor not found in ${_M22_APM_XML}")
    endif()
    string(REPLACE
        "  <include>csAirLink.xml</include>"
        "  <include>csAirLink.xml</include>\n  <include>m22.xml</include>"
        _M22_APM_UPDATED "${_M22_APM_CONTENT}"
    )
    file(WRITE "${_M22_APM_XML}" "${_M22_APM_UPDATED}")
    set(_M22_XML_CHANGED TRUE)
endif()
if (_M22_XML_CHANGED)
    file(WRITE "${_M22_STAMP_FILE}" "${_M22_SRC_HASH}\n")
    if (EXISTS "${_M22_DIALECT_XML}")
        file(TOUCH "${_M22_DIALECT_XML}")
    endif()
endif()

add_dependencies(${CMAKE_PROJECT_NAME} mavlink)
target_include_directories(${CMAKE_PROJECT_NAME}
                           PRIVATE ${mavlink_BINARY_DIR}/include/mavlink
                                   ${mavlink_BINARY_DIR}/include/mavlink/${QGC_MAVLINK_DIALECT}
)

# Generate lightweight MAVLinkEnums.h (enum typedefs only, no message pack/unpack code)
# plus MAVLinkEnumsQml.{h,cc} exposing every enum via Q_NAMESPACE/Q_ENUM_NS for QML.
set(MAVLINK_ENUMS_H "${CMAKE_BINARY_DIR}/MAVLinkEnums.h")
set(MAVLINK_ENUMS_QML_H "${CMAKE_BINARY_DIR}/MAVLinkEnumsQml.h")
set(MAVLINK_ENUMS_QML_CC "${CMAKE_BINARY_DIR}/MAVLinkEnumsQml.cc")
set(MAVLINK_ENUMS_GENERATOR "${CMAKE_SOURCE_DIR}/tools/generators/mavlink_enums.py")
add_custom_command(
    OUTPUT "${MAVLINK_ENUMS_H}" "${MAVLINK_ENUMS_QML_H}" "${MAVLINK_ENUMS_QML_CC}"
    COMMAND Python3::Interpreter "${MAVLINK_ENUMS_GENERATOR}" "${mavlink_BINARY_DIR}/include/mavlink"
            "${MAVLINK_ENUMS_H}" "${MAVLINK_ENUMS_QML_H}" "${MAVLINK_ENUMS_QML_CC}"
    DEPENDS mavlink "${MAVLINK_ENUMS_GENERATOR}" "${_M22_XML_SRC}"
    COMMENT "Generating MAVLinkEnums.h + MAVLinkEnumsQml.{h,cc}"
    VERBATIM
)
add_custom_target(mavlink_enums DEPENDS "${MAVLINK_ENUMS_H}" "${MAVLINK_ENUMS_QML_H}" "${MAVLINK_ENUMS_QML_CC}")
add_dependencies(${CMAKE_PROJECT_NAME} mavlink_enums)
# Ensure AUTOMOC runs after the generator
set_property(
    TARGET ${CMAKE_PROJECT_NAME}
    APPEND
    PROPERTY AUTOGEN_TARGET_DEPENDS mavlink_enums
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${CMAKE_BINARY_DIR}")

# Register the QML anchor files so AUTOMOC picks up Q_NAMESPACE + Q_ENUM_NS
set_source_files_properties("${MAVLINK_ENUMS_QML_H}" "${MAVLINK_ENUMS_QML_CC}" PROPERTIES GENERATED TRUE)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${MAVLINK_ENUMS_QML_H}" "${MAVLINK_ENUMS_QML_CC}")

# Generate MAVLinkInstanceFields.h (message ID → instance field name mapping)
set(MAVLINK_INSTANCE_FIELDS_H "${CMAKE_BINARY_DIR}/MAVLinkInstanceFields.h")
set(MAVLINK_INSTANCE_FIELDS_GENERATOR "${CMAKE_SOURCE_DIR}/tools/generators/mavlink_instance_fields.py")
set(MAVLINK_XML_DIR "${mavlink_SOURCE_DIR}/message_definitions/v1.0")
add_custom_command(
    OUTPUT "${MAVLINK_INSTANCE_FIELDS_H}"
    COMMAND Python3::Interpreter "${MAVLINK_INSTANCE_FIELDS_GENERATOR}"
            "${MAVLINK_XML_DIR}" "${QGC_MAVLINK_DIALECT}" "${MAVLINK_INSTANCE_FIELDS_H}"
    DEPENDS mavlink "${MAVLINK_INSTANCE_FIELDS_GENERATOR}" "${_M22_XML_SRC}"
    COMMENT "Generating MAVLinkInstanceFields.h"
    VERBATIM
)
add_custom_target(mavlink_instance_fields DEPENDS "${MAVLINK_INSTANCE_FIELDS_H}")
add_dependencies(${CMAKE_PROJECT_NAME} mavlink_instance_fields)

# Bundle the upstream component_metadata JSON schemas (referenced from the CPM dir, never
# vendored) so ComponentInformation validates metadata against the pinned QGC_MAVLINK_GIT_TAG.
set(MAVLINK_COMPONENT_METADATA_DIR "${mavlink_SOURCE_DIR}/component_metadata")
set(MAVLINK_SCHEMA_FILES
    "${MAVLINK_COMPONENT_METADATA_DIR}/parameter.schema.json"
    "${MAVLINK_COMPONENT_METADATA_DIR}/general.schema.json"
    "${MAVLINK_COMPONENT_METADATA_DIR}/actuators.schema.json"
    "${MAVLINK_COMPONENT_METADATA_DIR}/peripherals.schema.json"
    "${MAVLINK_COMPONENT_METADATA_DIR}/translation.schema.json"
)
qt_add_resources(${CMAKE_PROJECT_NAME} mavlink_component_metadata_schemas
    PREFIX "/json/component_metadata"
    BASE "${MAVLINK_COMPONENT_METADATA_DIR}"
    FILES ${MAVLINK_SCHEMA_FILES}
)

# ----------------------------------------------------------------------------
# LibEvents - MAVLink event handling
# ----------------------------------------------------------------------------
add_subdirectory(LibEvents)
add_subdirectory(Signing)
