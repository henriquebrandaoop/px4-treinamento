/****************************************************************************
 * Treinamento PX4 - Lab 3D: avisos para o operador
 * GABARITO
 ****************************************************************************/

#include "TiltMonitor.hpp"

TiltMonitor::TiltMonitor() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	// O tópico só aparece no "uorb top" depois do primeiro publish.
	// advertise() o anuncia já na partida.
	_tilt_status_pub.advertise();
}

TiltMonitor::~TiltMonitor()
{
	perf_free(_cycle_perf);
	perf_free(_interval_perf);
}

bool TiltMonitor::init()
{
	parameters_update(true);

	// Executa Run() a cada 20 ms (50 Hz), independente de quem publica o quê.
	ScheduleOnInterval(20_ms);
	return true;
}

void TiltMonitor::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_cycle_perf);
	perf_count(_interval_perf);

	parameters_update();

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (_last_run > 0) ? math::constrain((now - _last_run) * 1e-6f, 0.f, 0.1f) : 0.f;
	_last_run = now;

	// 1) Estado de armado. Na borda de subida (desarmado -> armado) zeramos
	//    as estatísticas do voo.
	vehicle_status_s vehicle_status;

	if (_vehicle_status_sub.update(&vehicle_status)) {
		const bool armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

		if (armed && !_status.armed) {
			_status.tilt_max = 0.f;
			_status.flight_time = 0.f;
		}

		_status.armed = armed;
	}

	// 2) No ar ou no chão?
	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_status.in_air = !land_detected.landed;
	}

	// 3) Atitude: pegamos sempre a amostra mais recente (copy), mesmo que
	//    ela já tenha sido lida antes.
	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.copy(&att)) {
		const matrix::Quatf q(att.q);
		const matrix::Eulerf euler(q);

		// R leva vetores do corpo (FRD) para a terra (NED).
		// R(2,2) = componente "para baixo" do eixo z do corpo = cos(tilt)
		const matrix::Dcmf R(q);
		const float tilt = acosf(math::constrain(R(2, 2), -1.f, 1.f));

		_status.roll = euler.phi();
		_status.pitch = euler.theta();
		_status.tilt = tilt;

		if (_status.armed) {
			_status.tilt_max = math::max(_status.tilt_max, tilt);
		}

		// Limite com histerese: entra acima de TRN_TILT_WARN e só sai abaixo
		// de (TRN_TILT_WARN - 2 graus). Sem isso, perto do limite o aviso
		// ligaria e desligaria dezenas de vezes por segundo.
		const float limit_deg = _param_trn_tilt_warn.get();
		const float tilt_deg = math::degrees(tilt);

		if (!_status.tilt_exceeded && tilt_deg > limit_deg) {
			_status.tilt_exceeded = true;

			// Só avisa em voo e respeitando o intervalo mínimo
			if (_status.armed && hrt_elapsed_time(&_last_warning) > WARNING_INTERVAL) {
				// Sem acentos: o STATUSTEXT do MAVLink tem 50 caracteres e
				// nem toda estação de solo lida bem com UTF-8.
				mavlink_log_critical(&_mavlink_log_pub, "Inclinacao %.1f graus acima do limite (%.1f)",
						     (double)tilt_deg, (double)limit_deg);
				_last_warning = hrt_absolute_time();
			}

		} else if (_status.tilt_exceeded && tilt_deg < limit_deg - HYSTERESIS_DEG) {
			_status.tilt_exceeded = false;

			if (_status.armed) {
				mavlink_log_info(&_mavlink_log_pub, "Inclinacao normalizada (%.0f graus)", (double)tilt_deg);
			}
		}
	}

	// 4) Tempo de voo
	if (_status.armed && _status.in_air) {
		_status.flight_time += dt;
	}

	// 5) Publica
	_status.timestamp = hrt_absolute_time();
	_tilt_status_pub.publish(_status);

	perf_end(_cycle_perf);
}

void TiltMonitor::parameters_update(bool force)
{
	// SubscriptionInterval: no máximo uma checagem por segundo
	if (_parameter_update_sub.updated() || force) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);	// limpa a flag "updated"

		// relê todos os parâmetros declarados em DEFINE_PARAMETERS
		updateParams();
	}
}

int TiltMonitor::print_status()
{
	PX4_INFO("limite TRN_TILT_WARN: %.1f graus | acima do limite: %s",
		 (double)_param_trn_tilt_warn.get(), _status.tilt_exceeded ? "SIM" : "não");
	PX4_INFO("armado: %s | no ar: %s", _status.armed ? "sim" : "não", _status.in_air ? "sim" : "não");
	PX4_INFO("tilt: %.1f graus | tilt máx: %.1f graus | tempo de voo: %.1f s",
		 (double)math::degrees(_status.tilt),
		 (double)math::degrees(_status.tilt_max),
		 (double)_status.flight_time);
	perf_print_counter(_cycle_perf);
	perf_print_counter(_interval_perf);
	return 0;
}

int TiltMonitor::task_spawn(int argc, char *argv[])
{
	TiltMonitor *instance = new TiltMonitor();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;	// não criamos task: rodamos na work queue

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

int TiltMonitor::custom_command(int argc, char *argv[])
{
	return print_usage("comando desconhecido");
}

int TiltMonitor::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lab 3D do treinamento PX4: calcula a inclinação a 50 Hz, publica tilt_status e avisa o QGC quando passa de TRN_TILT_WARN.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tilt_monitor", "treinamento");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tilt_monitor_main(int argc, char *argv[])
{
	return TiltMonitor::main(argc, argv);
}
