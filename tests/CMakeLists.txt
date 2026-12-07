function(formal_eskf_configure_test target_name)
    set_target_properties(${target_name} PROPERTIES
        CXX_EXTENSIONS OFF
        RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR})
    target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/support)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(
            ${target_name}
            PRIVATE
                -Wall
                -Wextra
                -Wpedantic
                -Wconversion
                -Wsign-conversion
                -UNDEBUG
                -fno-fast-math
                -ffp-contract=off
        )
    endif()
endfunction()

add_executable(test_scalar_standard unit/math/test_scalar.cpp)
target_link_libraries(test_scalar_standard PRIVATE formal_eskf::scalar_math)
formal_eskf_configure_test(test_scalar_standard)
add_test(NAME formal_eskf.scalar.standard COMMAND test_scalar_standard)
set_tests_properties(formal_eskf.scalar.standard PROPERTIES LABELS "unit;plan-source:tests/unit/math/test_scalar.cpp")

add_executable(test_barometric_altitude unit/runtime/height/test_barometric_altitude.cpp)
target_link_libraries(test_barometric_altitude PRIVATE formal_eskf::scalar_math)
formal_eskf_configure_test(test_barometric_altitude)
add_test(NAME formal_eskf.barometric_altitude.standard COMMAND test_barometric_altitude)
set_tests_properties(formal_eskf.barometric_altitude.standard PROPERTIES LABELS "unit;plan-source:tests/unit/runtime/height/test_barometric_altitude.cpp")

add_executable(test_case_runner tools/test_case_runner.cpp)
target_link_libraries(test_case_runner PRIVATE formal_eskf::scalar_math)
formal_eskf_configure_test(test_case_runner)
add_test(NAME formal_eskf.test_cases.TC-TOOL-test-cases-selection.host COMMAND test_case_runner)

add_executable(test_ring_buffer unit/runtime/test_ring_buffer.cpp)
target_link_libraries(test_ring_buffer PRIVATE formal_eskf::runtime)
formal_eskf_configure_test(test_ring_buffer)
add_test(NAME formal_eskf.runtime.ring_buffer COMMAND test_ring_buffer)
set_tests_properties(formal_eskf.runtime.ring_buffer PROPERTIES LABELS "unit;plan-source:tests/unit/runtime/test_ring_buffer.cpp")


if(FORMAL_ESKF_BUILD_EIGEN_BACKEND OR FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND OR
   FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND)
    # Independent eigenvalue oracle in core/test_covariance.cpp only.
    # PX4/CMSIS-DSP production targets never link Eigen.
    find_package(Eigen3 3.3 CONFIG REQUIRED)
endif()

function(formal_eskf_add_backend_test target_name source_name test_name library)
    get_filename_component(source_file "${source_name}.cpp" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    file(RELATIVE_PATH source_path "${PROJECT_SOURCE_DIR}" "${source_file}")
    set(test_labels "plan-source:${source_path}")
    if(source_path MATCHES "^tests/unit/")
        list(APPEND test_labels unit)
    endif()
    if(FORMAL_ESKF_BUILD_EIGEN_BACKEND)
        add_executable(${target_name} ${source_name}.cpp)
        target_link_libraries(${target_name} PRIVATE ${library} formal_eskf::linalg_eigen)
        target_compile_definitions(${target_name} PRIVATE EIGEN_RUNTIME_NO_MALLOC)
        formal_eskf_configure_test(${target_name})
        add_test(NAME ${test_name} COMMAND ${target_name})
        set_tests_properties(${test_name} PROPERTIES LABELS "${test_labels}")
    endif()

    if(FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND)
        set(px4_target ${target_name}_px4_matrix)
        add_executable(${px4_target} ${source_name}.cpp)
        target_link_libraries(${px4_target} PRIVATE ${library} formal_eskf::linalg_px4_matrix)
        target_compile_definitions(${px4_target} PRIVATE FORMAL_ESKF_TEST_PX4_MATRIX)
        if(target_name STREQUAL "test_eskf_covariance")
            target_link_libraries(${px4_target} PRIVATE Eigen3::Eigen)
        endif()
        formal_eskf_configure_test(${px4_target})
        string(REGEX REPLACE "\\.eigen$" "" px4_test_name "${test_name}")
        add_test(NAME ${px4_test_name}.px4_matrix COMMAND ${px4_target})
        set_tests_properties(${px4_test_name}.px4_matrix PROPERTIES LABELS "${test_labels}")
    endif()

    if(FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND)
        set(cmsis_target ${target_name}_cmsis_dsp)
        add_executable(${cmsis_target} ${source_name}.cpp)
        target_link_libraries(${cmsis_target} PRIVATE ${library} formal_eskf::linalg_cmsis_dsp)
        target_compile_definitions(${cmsis_target} PRIVATE FORMAL_ESKF_TEST_CMSIS_DSP)
        if(target_name STREQUAL "test_eskf_covariance")
            target_link_libraries(${cmsis_target} PRIVATE Eigen3::Eigen)
        endif()
        formal_eskf_configure_test(${cmsis_target})
        string(REGEX REPLACE "\\.eigen$" "" cmsis_test_name "${test_name}")
        add_test(NAME ${cmsis_test_name}.cmsis_dsp COMMAND ${cmsis_target})
        set_tests_properties(${cmsis_test_name}.cmsis_dsp PROPERTIES LABELS "${test_labels}")
    endif()
endfunction()

if(FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND)
    add_executable(test_cmsis_dsp_backend unit/math/test_cmsis_dsp_backend.cpp)
    target_link_libraries(test_cmsis_dsp_backend PRIVATE formal_eskf::linalg_cmsis_dsp)
    formal_eskf_configure_test(test_cmsis_dsp_backend)
    add_test(NAME formal_eskf.linalg.cmsis_dsp.storage COMMAND test_cmsis_dsp_backend)
    set_tests_properties(formal_eskf.linalg.cmsis_dsp.storage PROPERTIES LABELS "unit;plan-source:tests/unit/math/test_cmsis_dsp_backend.cpp")
endif()

formal_eskf_add_backend_test(test_linalg_eigen unit/math/test_linalg formal_eskf.linalg.eigen formal_eskf::linalg)
formal_eskf_add_backend_test(test_linalg_spd unit/math/test_spd_solve formal_eskf.linalg.spd formal_eskf::linalg)
formal_eskf_add_backend_test(test_so3_eigen unit/math/test_so3 formal_eskf.so3.eigen formal_eskf::so3)
formal_eskf_add_backend_test(test_so3_jacobian unit/math/test_so3_jacobian formal_eskf.so3.jacobian formal_eskf::so3)
formal_eskf_add_backend_test(test_geodetic_ecef unit/math/test_geodetic_ecef formal_eskf.geodetic_ecef.eigen formal_eskf::geodesy)
formal_eskf_add_backend_test(test_local_ned unit/math/test_local_ned formal_eskf.local_ned.eigen formal_eskf::geodesy)
formal_eskf_add_backend_test(test_origin_rebase runtime/test_origin_rebase formal_eskf.origin_rebase.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_height_datum runtime/test_height_datum formal_eskf.height_datum.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_frame_observations runtime/test_frame_observations formal_eskf.frame_observations.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_eskf_types core/test_types formal_eskf.types.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_sequence core/test_sequence formal_eskf.sequence.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_prediction unit/core/test_prediction formal_eskf.prediction.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_aggregate_prediction core/test_aggregate_prediction formal_eskf.aggregate_prediction.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_imu_accumulator unit/runtime/imu/test_accumulator formal_eskf.imu_accumulator.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_eskf_covariance core/test_covariance formal_eskf.covariance.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_injection core/test_injection_reset formal_eskf.injection.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_bias_reset unit/core/test_bias_reset formal_eskf.bias_reset.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_correction core/test_correction formal_eskf.correction.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_codegen core/test_codegen formal_eskf.codegen.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_eskf_innovation core/test_innovation formal_eskf.innovation.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_gnss_quality unit/runtime/gnss/test_quality formal_eskf.gnss_quality.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_gnss_fusion runtime/gnss/test_lifecycle formal_eskf.gnss_fusion.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_navigation_measurement runtime/gnss/test_measurement formal_eskf.navigation_measurement.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_navigation_reset runtime/gnss/test_reset formal_eskf.navigation_reset.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_bias_process_noise runtime/imu/test_bias_process_noise formal_eskf.bias_process_noise.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_imu_process_noise runtime/imu/test_process_noise formal_eskf.imu_process_noise.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_bias_limits runtime/imu/test_bias_limits formal_eskf.bias_limits.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_vertical_acceleration_health runtime/imu/test_vertical_health formal_eskf.vertical_acceleration_health.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_accelerometer_magnitude unit/runtime/gravity/test_magnitude formal_eskf.accelerometer_magnitude.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_accelerometer_conditions runtime/gravity/test_conditions formal_eskf.accelerometer_conditions.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_accelerometer_fusion runtime/gravity/test_fusion formal_eskf.accelerometer_fusion.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_bias_stability unit/runtime/imu/test_bias_stability formal_eskf.bias_stability.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_imu_bias_inhibition unit/runtime/imu/test_bias_inhibition formal_eskf.imu_bias_inhibition.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_accelerometer_sample runtime/gravity/test_sampling formal_eskf.accelerometer_sample.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_measurement_fusion runtime/test_measurement_fusion formal_eskf.measurement_fusion.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetic_model runtime/magnetic/test_model formal_eskf.magnetic_model.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_height_aiding runtime/height/test_height_aiding formal_eskf.height_aiding.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_height_observation unit/runtime/height/test_height_observation formal_eskf.height_observation.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_imu_prediction runtime/imu/test_prediction formal_eskf.imu_prediction.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_imu_history unit/runtime/imu/test_history formal_eskf.imu_history.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_precision runtime/session/test_precision formal_eskf.ins_precision.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_accumulation runtime/session/test_accumulation formal_eskf.ins_accumulation.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_gnss_controls runtime/session/test_gnss_controls formal_eskf.gnss_controls.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_bias_stability runtime/session/test_bias_stability formal_eskf.ins_bias_stability.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_zero_velocity runtime/fusion/test_zero_velocity formal_eskf.zero_velocity.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_zero_velocity runtime/session/test_zero_velocity formal_eskf.ins_zero_velocity.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_navigation_configuration runtime/session/test_navigation_configuration formal_eskf.navigation_configuration.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_navigation_output runtime/session/test_navigation_output formal_eskf.navigation_output.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_session runtime/session/test_session formal_eskf.ins_session.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_initialization runtime/session/test_initialization formal_eskf.ins_initialization.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_initial_attitude runtime/session/test_initial_attitude formal_eskf.ins_initial_attitude.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_initial_navigation runtime/session/test_initial_navigation formal_eskf.ins_initial_navigation.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_startup runtime/session/test_startup formal_eskf.ins_startup.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_staged runtime/session/test_staged formal_eskf.ins_staged.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_input_metadata runtime/session/test_input_metadata formal_eskf.ins_input_metadata.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_source runtime/session/test_source formal_eskf.ins_source.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_diagnostics runtime/session/test_diagnostics formal_eskf.ins_diagnostics.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ground_effect runtime/session/test_ground_effect formal_eskf.ground_effect.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_configuration runtime/session/test_configuration formal_eskf.ins_configuration.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_covariance_guard runtime/session/test_covariance_guard formal_eskf.covariance_guard.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_ins_continuity runtime/session/test_continuity formal_eskf.ins_continuity.eigen formal_eskf::runtime)
# Debug/sanitizer checks exercise the same forced paths over a short sequence.
# Release adds a full simulated hour; the registry names the duration explicitly.
foreach(target IN ITEMS test_ins_continuity test_ins_continuity_px4_matrix test_ins_continuity_cmsis_dsp)
    if(TARGET ${target})
        target_compile_definitions(${target} PRIVATE INS_ENDURANCE_SECONDS=$<IF:$<CONFIG:Release>,3600,60>)
    endif()
endforeach()
formal_eskf_add_backend_test(test_output_predictor runtime/session/test_output_predictor formal_eskf.output_predictor.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_observation_history runtime/history/test_observation_history formal_eskf.observation_history.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetometer_fusion runtime/magnetic/test_fusion formal_eskf.magnetometer_fusion.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetometer_lifecycle runtime/magnetic/test_lifecycle formal_eskf.magnetometer_lifecycle.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetic_field unit/runtime/magnetic/test_field formal_eskf.magnetic_field.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetometer_filter runtime/magnetic/test_filter formal_eskf.magnetometer_filter.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetic_heading unit/runtime/magnetic/test_heading formal_eskf.magnetic_heading.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetic_reference unit/runtime/magnetic/test_reference formal_eskf.magnetic_reference.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_magnetometer_reset unit/runtime/magnetic/test_reset formal_eskf.magnetometer_reset.eigen formal_eskf::runtime)
formal_eskf_add_backend_test(test_eskf_position core/test_position formal_eskf.position.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_velocity core/test_velocity formal_eskf.velocity.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_magnetometer core/test_magnetometer formal_eskf.magnetometer.eigen formal_eskf::core)
formal_eskf_add_backend_test(test_eskf_accelerometer core/test_accelerometer formal_eskf.accelerometer.eigen formal_eskf::core)

formal_eskf_add_backend_test(test_contracts common/test_contracts formal_eskf.common.contracts formal_eskf::runtime)

formal_eskf_add_backend_test(test_tilt_alignment unit/runtime/test_tilt_alignment formal_eskf.tilt_alignment.eigen formal_eskf::runtime)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
if(TARGET replay_ins)
    add_test(NAME formal_eskf.replay_geodesy
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/replay/test_replay_geodesy.py
            --binary $<TARGET_FILE:replay_ins>)
    add_test(NAME formal_eskf.replay_session
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/replay/test_replay_session.py
            --binary $<TARGET_FILE:replay_ins>)
endif()
if(FORMAL_ESKF_BUILD_EIGEN_BACKEND)
    separate_arguments(TEST_COMPILER_ARGS NATIVE_COMMAND "${CMAKE_CXX_COMPILER_ARG1} ${CMAKE_CXX_FLAGS}")
    list(TRANSFORM TEST_COMPILER_ARGS PREPEND "--compiler-arg=")
    add_test(NAME formal_eskf.common.compile_contracts
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/common/test_compile_contracts.py
            --compiler ${CMAKE_CXX_COMPILER} ${TEST_COMPILER_ARGS}
            --include-dir $<TARGET_PROPERTY:Eigen3::Eigen,INTERFACE_INCLUDE_DIRECTORIES>)
    set_tests_properties(formal_eskf.common.compile_contracts PROPERTIES LABELS "plan-source:tests/common/test_compile_contracts.py")
endif()

add_test(NAME formal_eskf.tools.test_plan
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/test_test_plan.py)

# Exercise the actual deployment binding with independently selected rate fixtures.
# Copy the production profile unchanged so its quoted config include resolves here.
foreach(RATE IN ITEMS 250 400 500)
    set(PROFILE_DIR "${CMAKE_CURRENT_BINARY_DIR}/rate-${RATE}")
    configure_file("${PROJECT_SOURCE_DIR}/integrations/px4/module/DeploymentProfile.hpp"
                   "${PROFILE_DIR}/DeploymentProfile.hpp" COPYONLY)
    configure_file("${PROJECT_SOURCE_DIR}/integrations/px4/module/DeploymentConfig.hpp"
                   "${PROFILE_DIR}/DefaultConfig.hpp" COPYONLY)
    file(READ "${PROFILE_DIR}/DefaultConfig.hpp" RATE_CONFIG)
    foreach(CHOICE IN ITEMS 250 400 500)
        if(RATE EQUAL CHOICE)
            set(SELECTED 1)
        else()
            set(SELECTED 0)
        endif()
        string(REGEX REPLACE "#define ESKF_CFG_INPUT_${CHOICE} [01]"
               "#define ESKF_CFG_INPUT_${CHOICE} ${SELECTED}" RATE_CONFIG "${RATE_CONFIG}")
    endforeach()
    file(WRITE "${PROFILE_DIR}/DeploymentConfig.hpp" "${RATE_CONFIG}")
    set(RATE_TARGET test_navigation_rate_${RATE})
    formal_eskf_add_backend_test(${RATE_TARGET} runtime/session/test_navigation_rate
        formal_eskf.navigation_rate_${RATE}.eigen formal_eskf::runtime)
    foreach(TARGET IN ITEMS ${RATE_TARGET} ${RATE_TARGET}_px4_matrix ${RATE_TARGET}_cmsis_dsp)
        if(TARGET ${TARGET})
            target_include_directories(${TARGET} PRIVATE "${PROFILE_DIR}")
        endif()
    endforeach()
endforeach()
