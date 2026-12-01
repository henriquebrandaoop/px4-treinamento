# Treinamento PX4 - Lab 4A (e lab 5A)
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

# Lab 5A: descomente a linha abaixo para compilar o teste unitário.
# Ele só é compilado no alvo de testes (make tests).
#px4_add_unit_gtest(SRC TiltGuardLogicTest.cpp)
