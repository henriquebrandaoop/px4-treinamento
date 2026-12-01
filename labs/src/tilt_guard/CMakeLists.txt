# Treinamento PX4 - Lab 4A + teste unitário do lab 5A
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

# Lab 5A: teste unitário da lógica. Só é compilado no alvo de testes
# (px4_sitl_test); no build normal esta linha não faz nada.
px4_add_unit_gtest(SRC TiltGuardLogicTest.cpp)
