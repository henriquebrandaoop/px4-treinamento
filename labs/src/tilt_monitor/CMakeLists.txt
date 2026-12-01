# Treinamento PX4 - Lab 3D
#
# Atenção: em módulos EXTERNOS não use "DEPENDS px4_work_queue" (ou outras
# bibliotecas internas do PX4). Os módulos externos são configurados antes
# dessas bibliotecas existirem no CMake; o binário final do PX4 já as linka.
px4_add_module(
	MODULE treinamento__tilt_monitor
	MAIN tilt_monitor
	EXTERNAL
	SRCS
		TiltMonitor.cpp
		TiltMonitor.hpp
	MODULE_CONFIG
		module.yaml
)
