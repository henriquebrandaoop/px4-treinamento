/****************************************************************************
 * Treinamento PX4 - Lab 4C: salto automático ("auto hop")
 * GABARITO
 ****************************************************************************/

#include "AutoHop.hpp"

#include <math.h>
#include <string.h>

AutoHop::AutoHop() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

bool AutoHop::init()
{
	parameters_update(true);
	ScheduleOnInterval(100_ms);	// 10 Hz
	return true;
}

void AutoHop::parameters_update(bool force)
{
	if (_parameter_update_sub.updated() || force) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();
	}
}

const char *AutoHop::state_name(State s)
{
	switch (s) {
	case State::Idle: return "Idle";

	case State::WaitTakeoffAck: return "WaitTakeoffAck";

	case State::WaitArmed: return "WaitArmed";

	case State::Climbing: return "Climbing";

	case State::Hovering: return "Hovering";

	case State::Landing: return "Landing";
	}

	return "?";
}

void AutoHop::set_state(State s)
{
	PX4_INFO("%s -> %s", state_name(_state), state_name(s));
	_state = s;
	_state_entered = hrt_absolute_time();
}

void AutoHop::finish(const char *reason)
{
	mavlink_log_info(&_mavlink_log_pub, "AutoHop: %s", reason);
	set_state(State::Idle);
}

void AutoHop::send_vehicle_command(uint32_t command, float param1, float param7)
{
	vehicle_command_s cmd{};
	cmd.command = command;
	cmd.param1 = param1;
	cmd.param2 = NAN;
	cmd.param3 = NAN;
	cmd.param4 = NAN;
	cmd.param5 = (double)NAN;
	cmd.param6 = (double)NAN;
	cmd.param7 = param7;
	cmd.target_system = _vehicle_status.system_id;
	cmd.target_component = _vehicle_status.component_id;
	cmd.source_system = _vehicle_status.system_id;
	cmd.source_component = _vehicle_status.component_id;
	cmd.from_external = false;
	cmd.timestamp = hrt_absolute_time();

	_pending_command = command;
	_vehicle_command_pub.publish(cmd);
}

bool AutoHop::check_ack(uint8_t &result)
{
	vehicle_command_ack_s ack;

	// Pode haver vários acks na fila (de outros comandos): lemos todos
	while (_vehicle_command_ack_sub.update(&ack)) {
		if (ack.command == _pending_command) {
			result = ack.result;
			return true;
		}
	}

	return false;
}

void AutoHop::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	parameters_update();

	_vehicle_status_sub.update(&_vehicle_status);
	_vehicle_local_position_sub.update(&_lpos);
	_home_position_sub.update(&_home);

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
	}

	const bool armed = (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);
	const float height = (_lpos.z_valid && _home.valid_lpos) ? -(_lpos.z - _home.z) : NAN;
	const hrt_abstime in_state = hrt_elapsed_time(&_state_entered);

	// Pedido de aborto: se estiver no ar, pousa; senão só volta ao Idle
	if (_abort_requested.load()) {
		_abort_requested.store(false);

		if (_state == State::Climbing || _state == State::Hovering) {
			send_vehicle_command(vehicle_command_s::VEHICLE_CMD_NAV_LAND);
			mavlink_log_warning(&_mavlink_log_pub, "AutoHop: abortado, pousando");
			set_state(State::Landing);

		} else if (_state != State::Idle && _state != State::Landing) {
			finish("abortado");
		}
	}

	// "go" só vale no Idle. Se chegar no meio de um salto, descartamos;
	// senão ele ficaria guardado e dispararia outro salto logo após pousar.
	if (_go_requested.load() && _state != State::Idle) {
		_go_requested.store(false);
		mavlink_log_warning(&_mavlink_log_pub, "AutoHop: ja em execucao, ignorando go");
	}

	// Se o piloto trocar de modo durante a subida ou o pairado, desistimos.
	if (_state == State::Climbing || _state == State::Hovering) {
		const uint8_t nav = _vehicle_status.nav_state;

		if (nav != vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF
		    && nav != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
			finish("piloto assumiu o controle");
			return;
		}
	}

	uint8_t result = 0;

	switch (_state) {
	case State::Idle:
		if (_go_requested.load()) {
			_go_requested.store(false);

			if (armed || !_landed) {
				mavlink_log_critical(&_mavlink_log_pub, "AutoHop: precisa estar desarmado e no chao");

			} else if (!_home.valid_alt) {
				mavlink_log_critical(&_mavlink_log_pub, "AutoHop: home ainda nao definido");

			} else {
				// NAV_TAKEOFF: param7 é altitude AMSL do alvo
				send_vehicle_command(vehicle_command_s::VEHICLE_CMD_NAV_TAKEOFF, NAN,
						     _home.alt + _param_trn_hop_alt.get());
				set_state(State::WaitTakeoffAck);
			}
		}

		break;

	case State::WaitTakeoffAck:
		if (check_ack(result)) {
			if (result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) {
				send_vehicle_command(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM,
						     static_cast<float>(vehicle_command_s::ARMING_ACTION_ARM));
				set_state(State::WaitArmed);

			} else {
				finish("decolagem recusada pelo commander");
			}

		} else if (in_state > ACK_TIMEOUT) {
			finish("sem resposta ao pedido de decolagem");
		}

		break;

	case State::WaitArmed:
		if (armed) {
			set_state(State::Climbing);

		} else if (check_ack(result) && result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) {
			finish("armar recusado (veja as mensagens de preflight)");

		} else if (in_state > ARM_TIMEOUT) {
			finish("nao armou a tempo");
		}

		break;

	case State::Climbing:
		if (PX4_ISFINITE(height) && height >= _param_trn_hop_alt.get() - 0.3f) {
			mavlink_log_info(&_mavlink_log_pub, "AutoHop: %.1f m, pairando %.0f s",
					 (double)height, (double)_param_trn_hop_time.get());
			set_state(State::Hovering);

		} else if (in_state > CLIMB_TIMEOUT) {
			send_vehicle_command(vehicle_command_s::VEHICLE_CMD_NAV_LAND);
			mavlink_log_warning(&_mavlink_log_pub, "AutoHop: subida demorou demais, pousando");
			set_state(State::Landing);
		}

		break;

	case State::Hovering:
		if (in_state > static_cast<hrt_abstime>(_param_trn_hop_time.get() * 1e6f)) {
			send_vehicle_command(vehicle_command_s::VEHICLE_CMD_NAV_LAND);
			set_state(State::Landing);
		}

		break;

	case State::Landing:
		if (!armed) {
			finish("salto concluido");
		}

		break;
	}
}

int AutoHop::print_status()
{
	PX4_INFO("estado: %s (há %.1f s)", state_name(_state), (double)(hrt_elapsed_time(&_state_entered) * 1e-6f));
	PX4_INFO("altura alvo: %.1f m | tempo pairando: %.0f s",
		 (double)_param_trn_hop_alt.get(), (double)_param_trn_hop_time.get());
	return 0;
}

int AutoHop::task_spawn(int argc, char *argv[])
{
	AutoHop *instance = new AutoHop();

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

int AutoHop::custom_command(int argc, char *argv[])
{
	if (!is_running()) {
		print_usage("o módulo não está rodando");
		return 1;
	}

	if (!strcmp(argv[0], "go")) {
		get_instance()->_go_requested.store(true);
		return 0;
	}

	if (!strcmp(argv[0], "abort")) {
		get_instance()->_abort_requested.store(true);
		return 0;
	}

	return print_usage("comando desconhecido");
}

int AutoHop::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lab 4C do treinamento PX4: decola até TRN_HOP_ALT, paira TRN_HOP_TIME segundos e pousa, comandando o commander via vehicle_command.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("auto_hop", "treinamento");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("go", "Executa um salto");
	PRINT_MODULE_USAGE_COMMAND_DESCR("abort", "Interrompe (pousa se estiver no ar)");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int auto_hop_main(int argc, char *argv[])
{
	return AutoHop::main(argc, argv);
}
