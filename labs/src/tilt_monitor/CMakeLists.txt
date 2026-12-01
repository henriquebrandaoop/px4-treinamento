# Treinamento PX4 - Labs 3B, 3C e 3D
# TODO (lab 3C): adicione MODULE_CONFIG module.yaml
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
)
