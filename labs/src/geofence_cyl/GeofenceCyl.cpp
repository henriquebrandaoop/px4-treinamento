/****************************************************************************
 * Treinamento PX4 - Lab 4B: geocerca cilíndrica
 * GABARITO
 ****************************************************************************/

#include "GeofenceCyl.hpp"

#include <math.h>

GeofenceCyl::GeofenceCyl() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

bool GeofenceCyl::init()
{
	parameters_update(true);

	// 10 Hz é suficiente: a posição não muda tanto em 100 ms.
	ScheduleOnInterval(100_ms);
	return true;
}

void GeofenceCyl::parameters_update(bool force)
{
	if (_parameter_update_sub.updated() || force) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();
	}
}

void GeofenceCyl::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	parameters_update();

	_vehicle_local_position_sub.update(&_lpos);
	_home_position_sub.update(&_home);

	if (_vehicle_status_sub.update(&_vehicle_status)) {
		// Desarmou: rearma a geocerca para o próximo voo
		if (_vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
			_breached = false;
		}
	}

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_in_air = !land_detected.landed;
	}

	// Sem posição local válida ou sem home, não há o que fazer
	if (!_lpos.xy_valid || !_lpos.z_valid || !_home.valid_lpos) {
		return;
	}

	// Referencial local NED: x = norte, y = leste, z = para baixo
	const float dx = _lpos.x - _home.x;
	const float dy = _lpos.y - _home.y;
	_horizontal_dist = sqrtf(dx * dx + dy * dy);
	_height = -(_lpos.z - _home.z);		// z cresce para baixo

	const bool armed = (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

	if (!_param_trn_gf_en.get() || !armed || !_in_air || _breached) {
		return;
	}

	const bool out_radius = _horizontal_dist > _param_trn_gf_rad.get();
	const bool out_height = _height > _param_trn_gf_alt.get();

	if (out_radius || out_height) {
		_breached = true;

		if (out_radius) {
			mavlink_log_critical(&_mavlink_log_pub, "Geocerca TRN: %.0f m do home (limite %.0f), RTL",
					     (double)_horizontal_dist, (double)_param_trn_gf_rad.get());

		} else {
			mavlink_log_critical(&_mavlink_log_pub, "Geocerca TRN: %.0f m de altura (limite %.0f), RTL",
					     (double)_height, (double)_param_trn_gf_alt.get());
		}

		send_vehicle_command(vehicle_command_s::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
	}
}

void GeofenceCyl::send_vehicle_command(uint32_t command)
{
	vehicle_command_s cmd{};
	cmd.command = command;
	cmd.param1 = NAN;
	cmd.param2 = NAN;
	cmd.param3 = NAN;
	cmd.param4 = NAN;
	cmd.param5 = (double)NAN;
	cmd.param6 = (double)NAN;
	cmd.param7 = NAN;
	cmd.target_system = _vehicle_status.system_id;
	cmd.target_component = _vehicle_status.component_id;
	cmd.source_system = _vehicle_status.system_id;
	cmd.source_component = _vehicle_status.component_id;
	cmd.from_external = false;
	cmd.timestamp = hrt_absolute_time();
	_vehicle_command_pub.publish(cmd);
}

int GeofenceCyl::print_status()
{
	PX4_INFO("habilitada: %s | raio: %.0f m | altura: %.0f m",
		 _param_trn_gf_en.get() ? "sim" : "não",
		 (double)_param_trn_gf_rad.get(), (double)_param_trn_gf_alt.get());
	PX4_INFO("home válido: %s | distância: %.1f m | altura: %.1f m | violada neste voo: %s",
		 _home.valid_lpos ? "sim" : "não",
		 (double)_horizontal_dist, (double)_height, _breached ? "sim" : "não");
	return 0;
}

int GeofenceCyl::task_spawn(int argc, char *argv[])
{
	GeofenceCyl *instance = new GeofenceCyl();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("falha de alocação");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int GeofenceCyl::custom_command(int argc, char *argv[])
{
	return print_usage("comando desconhecido");
}

int GeofenceCyl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lab 4B do treinamento PX4: geocerca cilíndrica centrada no home (TRN_GF_RAD, TRN_GF_ALT). Ao violar, pede RTL.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("geofence_cyl", "treinamento");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int geofence_cyl_main(int argc, char *argv[])
{
	return GeofenceCyl::main(argc, argv);
}
