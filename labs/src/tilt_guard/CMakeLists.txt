# Treinamento PX4 - Lab 4A
px4_add_module(
	MODULE treinamento__tilt_guard
	MAIN tilt_guard
	EXTERNAL
	SRCS
		TiltGuard.cpp
		TiltGuard.hpp
		TiltGuardLogic.hpp
	MODULE_CONFIG
		module.yaml
)
