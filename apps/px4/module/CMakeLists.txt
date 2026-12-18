# install.py copies the core into this module. No source checkout is needed.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/core/include/formal_eskf/eskf/eskf.hpp")
	message(FATAL_ERROR "Install the complete formal-eskf PX4 package, including core/include")
endif()

# Keep all translation units, including the module fixture, on the packaged profile.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/DeploymentConfig.hpp" FORMAL_ESKF_CONFIG)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/DeploymentConfig.hpp")
foreach(OPTION CODEGEN QUAT_APPROX RESET_APPROX MAG_TILT ZUPT)
	if(NOT FORMAL_ESKF_CONFIG MATCHES "#define ESKF_CFG_${OPTION} ([01])[\r\n]")
		message(FATAL_ERROR "Missing or invalid ESKF_CFG_${OPTION} in DeploymentConfig.hpp")
	endif()
	list(APPEND FORMAL_ESKF_ALGORITHMS "ESKF_${OPTION}=${CMAKE_MATCH_1}")
endforeach()

px4_add_module(
	MODULE modules__formal_eskf
	MAIN formal_eskf
	SRCS
		FormalEskf.cpp
		FormalEskfOutput.cpp
	DEPENDS px4_work_queue geo world_magnetic_model
)
target_include_directories(modules__formal_eskf PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/core/include")
set_target_properties(modules__formal_eskf PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED YES)
target_compile_definitions(modules__formal_eskf PRIVATE ${FORMAL_ESKF_ALGORITHMS})
# Override PX4's relaxed floating-point options for this numerical core only.
target_compile_options(modules__formal_eskf PRIVATE -fno-fast-math -ffp-contract=off -fstack-usage -fno-exceptions -fno-rtti)
# Scalar domain checks intentionally distinguish exact zero, including signed zero.
target_compile_options(modules__formal_eskf PRIVATE -Wno-float-equal)

# Opt-in host tests run the real module/uORB with controlled time and timer dispatch.
option(FORMAL_ESKF_MODULE_TESTS "Build formal-eskf PX4 module behavior tests" OFF)
if(FORMAL_ESKF_MODULE_TESTS)
	add_executable(formal_eskf_module_test EXCLUDE_FROM_ALL
		tests/ModuleTest.cpp
		tests/ConsumerTest.cpp
		tests/DiagnosticsTest.cpp
		tests/FailureTest.cpp
		tests/ConfigurationTest.cpp
		tests/LifecycleTest.cpp
		tests/InputTest.cpp
		tests/TimingTest.cpp
		tests/ImuTest.cpp
		tests/ProfileTest.cpp
		tests/GnssTest.cpp
		tests/HeightTest.cpp
		tests/MagneticTest.cpp
		tests/GravityTest.cpp)
	target_include_directories(formal_eskf_module_test PRIVATE
		"${CMAKE_CURRENT_SOURCE_DIR}"
		"${CMAKE_CURRENT_SOURCE_DIR}/core/include"
		"${PX4_SOURCE_DIR}/src/modules/mc_att_control/AttitudeControl"
		"${PX4_SOURCE_DIR}/src/modules/sensors")
	set_target_properties(formal_eskf_module_test PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED YES)
	target_compile_definitions(formal_eskf_module_test PRIVATE MODULE_NAME="formal_eskf_test"
		${FORMAL_ESKF_ALGORITHMS})
	# The fixture invokes the pinned land detector's private Run; production builds retain access checks.
	target_compile_options(formal_eskf_module_test PRIVATE -fno-access-control -fno-fast-math -ffp-contract=off
		-fno-exceptions -fno-rtti -Wno-float-equal -Werror)
	target_link_libraries(formal_eskf_module_test PRIVATE modules__formal_eskf
		px4_layer px4_platform uORB systemlib cdev px4_work_queue px4_daemon
		work_queue parameters events perf tinybson uorb_msgs geo world_magnetic_model
		health_and_arming_checks mode_util modules__mc_att_control modules__mc_pos_control GotoControl motion_planning modules__land_detector vehicle_imu vehicle_air_data modules__logger version)
	target_link_options(formal_eskf_module_test PRIVATE
		-Wl,--wrap=hrt_absolute_time -Wl,--wrap=hrt_call_after -Wl,--wrap=hrt_cancel -Wl,--wrap=hrt_cancel_sync
		-Wl,--wrap=pthread_mutex_init
		-Wl,--wrap=pthread_mutex_lock
		-Wl,--wrap=pthread_mutex_trylock
		-Wl,--wrap=_ZN4uORB7Manager11orb_publishEPK12orb_metadataPvPKv
		-Wl,--wrap=_ZnwmRKSt9nothrow_t
		-Wl,--wrap=_Z27get_mag_declination_degreesff
		-Wl,--wrap=_Z27get_mag_inclination_degreesff
		-Wl,--wrap=_Z22get_mag_strength_gaussff
		-Wl,--wrap=perf_alloc -Wl,--wrap=perf_free
		-Wl,--wrap=malloc -Wl,--wrap=calloc
		-Wl,--wrap=_ZN4uORB7Manager17register_callbackEPvPNS_20SubscriptionCallbackE)
	enable_testing()
	add_test(NAME formal_eskf.module COMMAND formal_eskf_module_test)
	add_test(NAME formal_eskf.module.registry COMMAND formal_eskf_module_test --check-runner)
	set_tests_properties(formal_eskf.module PROPERTIES TIMEOUT 600)
	set_tests_properties(formal_eskf.module.registry PROPERTIES TIMEOUT 15)

	# Real work-queue/hrt tests compile the same production sources with call probes.
	# They have no controlled-clock or scheduler wrappers from ModuleTest.cpp.
	if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
		message(FATAL_ERROR "The real scheduling probes require the pinned Linux/GCC host toolchain")
	endif()
	add_executable(formal_eskf_scheduling_test EXCLUDE_FROM_ALL
		tests/SchedulingTest.cpp tests/SchedulingProbe.cpp FormalEskf.cpp FormalEskfOutput.cpp)
	target_include_directories(formal_eskf_scheduling_test PRIVATE
		"${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/core/include")
	set_target_properties(formal_eskf_scheduling_test PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED YES)
	target_compile_definitions(formal_eskf_scheduling_test PRIVATE MODULE_NAME="formal_eskf" ${FORMAL_ESKF_ALGORITHMS})
	target_compile_options(formal_eskf_scheduling_test PRIVATE
		-fno-access-control -fno-fast-math -ffp-contract=off -fno-exceptions -fno-rtti -Wno-float-equal -Werror
		-fstack-usage -finstrument-functions
		-finstrument-functions-exclude-file-list=/usr/include/,/core/include/,/platforms/,/src/lib/)
	target_link_libraries(formal_eskf_scheduling_test PRIVATE lockstep_scheduler
		px4_layer px4_platform uORB systemlib cdev px4_work_queue px4_daemon
		work_queue parameters events perf tinybson uorb_msgs geo world_magnetic_model modules__logger version)
	target_link_options(formal_eskf_scheduling_test PRIVATE -Wl,--wrap=pthread_mutex_unlock
		-Wl,--wrap=hrt_call_after -Wl,--wrap=hrt_cancel_sync)
	foreach(CALL malloc calloc realloc fputs open fopen write send nanosleep pthread_mutex_lock perf_begin perf_end
		_ZN3px49WorkQueue3AddEPNS_8WorkItemE _Znwm _Znam _ZnwmRKSt9nothrow_t _ZnamRKSt9nothrow_t)
		target_link_options(formal_eskf_scheduling_test PRIVATE -Wl,--wrap=${CALL})
	endforeach()
	set(FORMAL_ESKF_SCHEDULER_SANITIZER "" CACHE STRING "Scheduling test instrumentation: empty, address,undefined, or thread")
	if(FORMAL_ESKF_SCHEDULER_SANITIZER)
		if(NOT FORMAL_ESKF_SCHEDULER_SANITIZER MATCHES "^(address,undefined|thread)$")
			message(FATAL_ERROR "Unsupported scheduling test sanitizer")
		endif()
		target_compile_options(formal_eskf_scheduling_test PRIVATE
			-fsanitize=${FORMAL_ESKF_SCHEDULER_SANITIZER} -fno-omit-frame-pointer -fno-merge-all-constants)
		target_link_options(formal_eskf_scheduling_test PRIVATE -fsanitize=${FORMAL_ESKF_SCHEDULER_SANITIZER})
	endif()
	set(SCHEDULER_CASES callbacks stalled_delivery lifecycle restart_overlap forced_stop timer_stop resources
		timer timer_ordering timer_self_cancel lockstep_waits)
	set(SCHEDULER_LOAD TRUE)
	foreach(OPTION INPUT_250 WMM BAROMETER GRAVITY_AIDING ZUPT)
		if(NOT FORMAL_ESKF_CONFIG MATCHES "#define ESKF_CFG_${OPTION} 1[\r\n]")
			set(SCHEDULER_LOAD FALSE)
		endif()
	endforeach()
	if(FORMAL_ESKF_CONFIG MATCHES "#define ESKF_CFG_IMU_ACCUMULATION 1[\r\n]")
		set(SCHEDULER_LOAD FALSE)
	endif()
	if(SCHEDULER_LOAD)
		list(APPEND SCHEDULER_CASES load)
	endif()
	foreach(CASE IN LISTS SCHEDULER_CASES)
		add_test(NAME formal_eskf.scheduler.${CASE}
			COMMAND formal_eskf_scheduling_test --case PX4.scheduler.${CASE})
		set_tests_properties(formal_eskf.scheduler.${CASE} PROPERTIES TIMEOUT 120)
	endforeach()
endif()
