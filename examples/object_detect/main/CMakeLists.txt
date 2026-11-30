set(src_dirs        ./)

set(include_dirs    ./)

set(requires who_detect_app espressif__esp_codec_dev espressif__esp32_s3_eye_noglib)

set(detect_component ${DETECT_MODEL} espressif__${DETECT_MODEL})

idf_component_register(SRC_DIRS ${src_dirs} INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})
idf_component_optional_requires(PUBLIC ${detect_component})

file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/model_selection.hpp" ACTIVE_MODEL_LINE REGEX "^#define ACTIVE_MODEL ")

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/model_selection.hpp")

if(ACTIVE_MODEL_LINE MATCHES "MODEL_YOLOV8$")
    target_add_binary_data(${COMPONENT_LIB} "models/yolov8n_split_s3.espdl" BINARY)

elseif(ACTIVE_MODEL_LINE MATCHES "MODEL_YOLOV9$")
    target_add_binary_data(${COMPONENT_LIB} "models/yolov9t_split_s3.espdl" BINARY)
elseif(ACTIVE_MODEL_LINE MATCHES "MODEL_YOLO11$")
    target_add_binary_data(${COMPONENT_LIB} "models/yolo11n_split_s3.espdl" BINARY)
endif()