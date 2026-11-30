# SLAM ground - terrain classification of SLAM point clouds + terrain model export
option( PLUGIN_STANDARD_QSLAMGROUND "Install qSlamGround plugin" ON )

if( PLUGIN_STANDARD_QSLAMGROUND )
	project( QSLAMGROUND_PLUGIN )

	# CloudCompare 2.14.beta builds with QStringBuilder; plain QString concatenation is used here
	remove_definitions( -DQT_USE_QSTRINGBUILDER )

	AddPlugin( NAME ${PROJECT_NAME} )

	# CloudCompare 2.14.beta (Qt 6) holds scalar fields in shared pointers, 2.14.alpha (Qt 5) in raw pointers
	file( READ "${CMAKE_SOURCE_DIR}/libs/qCC_db/include/ccScalarField.h" SLAMGND_SF_HEADER )
	if( SLAMGND_SF_HEADER MATCHES "using Shared" )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE SLAMGND_CC_SHARED_SF )
	endif()

	set( SLAMGND_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/core" )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamGround.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/CCCompat.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/GroundDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamGround.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/src/GroundDialog.cpp
			${SLAMGND_CORE_DIR}/GroundCore.h
			${SLAMGND_CORE_DIR}/GroundCore.cpp
			${SLAMGND_CORE_DIR}/DtmExport.h
			${SLAMGND_CORE_DIR}/DtmExport.cpp
	)
	target_include_directories( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include
			${SLAMGND_CORE_DIR}
	)
	set_target_properties( ${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${PROJECT_NAME} PRIVATE /bigobj /O2 /utf-8 )
		# CloudCompare ships an older msvcp140.dll: avoid the constexpr std::mutex crash (VS 2022 17.10+)
		target_compile_definitions( ${PROJECT_NAME} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endif()
