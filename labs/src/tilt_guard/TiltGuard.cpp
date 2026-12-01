/****************************************************************************
 * Treinamento PX4 - Lab 4A: guardião de inclinação
 * PONTO DE PARTIDA
 ****************************************************************************/

#include "TiltGuard.hpp"

#include <math.h>

TiltGuard::TiltGuard() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

bool TiltGuard::init()
{
	parameters_update(true);

	// Em vez de ScheduleOnInterval, registramos um callback: a work queue
	// chama Run() sempre que sai uma amostra nova de tilt_status.
	if (!_tilt_status_sub.registerCallback()) {
		PX4_ERR("falha ao registrar callback em tilt_status");
		return false;
	}

	return true;
}

void TiltGuard::parameters_update(bool force)
{
	if (_parameter_update_sub.updated() || force) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();

		_logic.configure(math::radians(_param_trn_grd_tilt.get()),
				 math::radians(HYSTERESIS_DEG),
				 static_cast<uint64_t>(_param_trn_grd_time.get() * 1e6f));
	}
}

void TiltGuard::Run()
{
	if (should_exit()) {
		_tilt_status_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	parameters_update();

	_vehicle_status_sub.update(&_vehicle_status);

	tilt_status_s tilt;

	if (!_tilt_status_sub.update(&tilt)) {
		return;
	}

	_last_tilt = tilt;

	if (!_param_trn_grd_en.get()) {
		return;
	}

	// TODO: chame _logic.update(...) com os dados de tilt_status.
	//       Se retornar true: incremente _trigger_count, avise o QGC com
	//       mavlink_log_critical(&_mavlink_log_pub, ...) e chame send_land_command().
}

void TiltGuard::send_land_command()
{
	vehicle_command_s cmd{};

	// TODO: monte o comando de pouso.
	//  - cmd.command = vehicle_command_s::VEHICLE_CMD_NAV_LAND
	//  - param1..param7 = NAN  ("não especificado": pousa onde está)
	//    (param5 e param6 são double: use (double)NAN)
	//  - target_system/target_component e source_system/source_component
	//    = _vehicle_status.system_id / _vehicle_status.component_id
	//  - from_external = false
	//  - timestamp = hrt_absolute_time()
	// Depois publique com _vehicle_command_pub.publish(cmd).
	(void)cmd;
}

int TiltGuard::print_status()
{
	PX4_INFO("habilitado: %s | limite: %.1f graus por %.2f s",
		 _param_trn_grd_en.get() ? "sim" : "não",
		 (double)_param_trn_grd_tilt.get(), (double)_param_trn_grd_time.get());
	PX4_INFO("estado: %s | tilt atual: %.1f graus | disparos: %" PRIu32,
		 TiltGuardLogic::state_name(_logic.state()),
		 (double)math::degrees(_last_tilt.tilt), _trigger_count);
	return 0;
}

int TiltGuard::task_spawn(int argc, char *argv[])
{
	TiltGuard *instance = new TiltGuard();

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

int TiltGuard::custom_command(int argc, char *argv[])
{
	return print_usage("comando desconhecido");
}

int TiltGuard::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lab 4A do treinamento PX4: comanda pouso se a inclinação passar de TRN_GRD_TILT por mais de TRN_GRD_TIME.
Depende do tópico tilt_status (módulo tilt_monitor).

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tilt_guard", "treinamento");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tilt_guard_main(int argc, char *argv[])
{
	return TiltGuard::main(argc, argv);
}
