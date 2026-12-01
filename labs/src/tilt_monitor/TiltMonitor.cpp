/****************************************************************************
 * Treinamento PX4 - Lab 3B: monitor de inclinação em work queue
 * PONTO DE PARTIDA
 ****************************************************************************/

#include "TiltMonitor.hpp"

TiltMonitor::TiltMonitor() :
	// TODO: escolha a work queue. Para um monitor sem pressa, lp_default.
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

TiltMonitor::~TiltMonitor()
{
	perf_free(_cycle_perf);
	perf_free(_interval_perf);
}

bool TiltMonitor::init()
{
	// TODO: agende Run() a cada 20 ms (50 Hz) com ScheduleOnInterval().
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

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (_last_run > 0) ? math::constrain((now - _last_run) * 1e-6f, 0.f, 0.1f) : 0.f;
	_last_run = now;

	// 1) Armado?
	vehicle_status_s vehicle_status;

	if (_vehicle_status_sub.update(&vehicle_status)) {
		const bool armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

		// TODO: na borda de subida (desarmado -> armado) zere tilt_max e flight_time

		_status.armed = armed;
	}

	// 2) TODO: no ar ou no chão? Leia vehicle_land_detected e preencha
	//          _status.in_air = !land_detected.landed

	// 3) Atitude
	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.copy(&att)) {
		const matrix::Quatf q(att.q);

		// TODO: calcule roll e pitch (matrix::Eulerf) e a inclinação total.
		//       Inclinação = ângulo entre o eixo z do corpo e a vertical:
		//         const matrix::Dcmf R(q);
		//         tilt = acosf(math::constrain(R(2, 2), -1.f, 1.f));
		//       Atualize _status.roll, _status.pitch, _status.tilt e, se armado,
		//       _status.tilt_max.
		(void)q;
	}

	// 4) TODO: se armado e no ar, acumule dt em _status.flight_time
	(void)dt;

	// 5) TODO: preencha _status.timestamp e publique com _tilt_status_pub.publish()

	perf_end(_cycle_perf);
}

int TiltMonitor::print_status()
{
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
Lab 3B do treinamento PX4: calcula a inclinação do veículo a 50 Hz e publica tilt_status.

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
