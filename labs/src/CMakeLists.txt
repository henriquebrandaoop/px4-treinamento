# O tilt_guard depende do tópico tilt_status, publicado pelo tilt_monitor.
set(config_module_list_external
	tilt_monitor
	tilt_guard
	PARENT_SCOPE
)
