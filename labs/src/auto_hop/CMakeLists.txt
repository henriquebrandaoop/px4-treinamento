# Treinamento PX4 - Lab 4C
px4_add_module(
	MODULE treinamento__auto_hop
	MAIN auto_hop
	EXTERNAL
	SRCS
		AutoHop.cpp
		AutoHop.hpp
	MODULE_CONFIG
		module.yaml
)
