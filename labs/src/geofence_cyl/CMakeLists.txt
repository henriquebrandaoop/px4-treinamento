# Treinamento PX4 - Lab 4B
px4_add_module(
	MODULE treinamento__geofence_cyl
	MAIN geofence_cyl
	EXTERNAL
	SRCS
		GeofenceCyl.cpp
		GeofenceCyl.hpp
	MODULE_CONFIG
		module.yaml
)
