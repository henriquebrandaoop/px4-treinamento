# Treinamento PX4 - Lab 3A
px4_add_module(
	MODULE treinamento__attitude_monitor
	MAIN attitude_monitor
	STACK_MAIN 2000
	EXTERNAL
	SRCS
		AttitudeMonitor.cpp
		AttitudeMonitor.hpp
	DEPENDS
)
