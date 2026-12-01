# Módulos externos que entram no build do PX4.
#
# Deixe descomentado só o que já existe e compila. A cada lab, descomente o
# módulo correspondente:
#   3A: attitude_monitor
#   3B, 3C, 3D: tilt_monitor        (precisa de msg/TiltStatus.msg, lab 3B)
#   4A: tilt_guard                  (precisa do tilt_monitor)
#   4B: geofence_cyl
#   4C: auto_hop
set(config_module_list_external
	attitude_monitor
	#tilt_monitor
	#tilt_guard
	#geofence_cyl
	#auto_hop
	PARENT_SCOPE
)
