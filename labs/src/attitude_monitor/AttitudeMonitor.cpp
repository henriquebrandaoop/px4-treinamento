/****************************************************************************
 * Treinamento PX4 - Lab 3A: monitor de atitude
 * GABARITO
 ****************************************************************************/

#include "AttitudeMonitor.hpp"

#include <stdlib.h>
#include <string.h>

AttitudeMonitor::AttitudeMonitor(float rate_hz) :
	_rate_hz(rate_hz)
{
}

void AttitudeMonitor::run()
{
	const uint32_t period_us = static_cast<uint32_t>(1e6f / _rate_hz);

	while (!should_exit()) {

		vehicle_attitude_s att{};

		// update() só retorna true (e copia o dado) se chegou uma amostra nova
		// desde a última leitura.
		if (_vehicle_attitude_sub.update(&att)) {

			// q = [w, x, y, z], rotação do corpo (FRD) para a terra (NED)
			const matrix::Quatf q(att.q);
			_euler = matrix::Eulerf(q);
			_last_timestamp = att.timestamp;
			_samples++;

			if (_verbose) {
				PX4_INFO("roll: %7.2f  pitch: %7.2f  yaw: %7.2f  [graus]",
					 (double)math::degrees(_euler.phi()),
					 (double)math::degrees(_euler.theta()),
					 (double)math::degrees(_euler.psi()));
			}
		}

		// dorme até o próximo ciclo. Repare: o tópico é publicado a ~250 Hz,
		// mas nós só olhamos para ele na taxa que escolhemos.
		px4_usleep(period_us);
	}
}

int AttitudeMonitor::print_status()
{
	PX4_INFO("taxa: %.1f Hz | amostras lidas: %" PRIu32 " | impressão: %s",
		 (double)_rate_hz, _samples, _verbose ? "ligada" : "desligada");

	if (_last_timestamp > 0) {
		PX4_INFO("última atitude (há %.2f s): roll %.2f  pitch %.2f  yaw %.2f [graus]",
			 (double)(hrt_elapsed_time(&_last_timestamp) * 1e-6f),
			 (double)math::degrees(_euler.phi()),
			 (double)math::degrees(_euler.theta()),
			 (double)math::degrees(_euler.psi()));

	} else {
		PX4_INFO("nenhuma amostra de vehicle_attitude recebida ainda");
	}

	return 0;
}

int AttitudeMonitor::task_spawn(int argc, char *argv[])
{
	_task_id = px4_task_spawn_cmd("attitude_monitor",
				      SCHED_DEFAULT,
				      SCHED_PRIORITY_DEFAULT,
				      2000,			// stack em bytes
				      (px4_main_t)&run_trampoline,
				      (char *const *)argv);

	if (_task_id < 0) {
		_task_id = -1;
		return -errno;
	}

	return 0;
}

AttitudeMonitor *AttitudeMonitor::instantiate(int argc, char *argv[])
{
	float rate_hz = 2.f;

	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;

	// "-r <Hz>" define a taxa de impressão
	while ((ch = px4_getopt(argc, argv, "r:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'r':
			rate_hz = strtof(myoptarg, nullptr);
			break;

		default:
			print_usage("opção desconhecida");
			return nullptr;
		}
	}

	if (!(rate_hz >= 0.1f && rate_hz <= 50.f)) {
		print_usage("a taxa deve estar entre 0.1 e 50 Hz");
		return nullptr;
	}

	AttitudeMonitor *instance = new AttitudeMonitor(rate_hz);

	if (instance == nullptr) {
		PX4_ERR("falha de alocação");
	}

	return instance;
}

int AttitudeMonitor::custom_command(int argc, char *argv[])
{
	if (!is_running()) {
		print_usage("o módulo não está rodando");
		return 1;
	}

	// "attitude_monitor quiet" / "attitude_monitor verbose"
	if (!strcmp(argv[0], "quiet")) {
		get_instance()->_verbose = false;
		return 0;
	}

	if (!strcmp(argv[0], "verbose")) {
		get_instance()->_verbose = true;
		return 0;
	}

	return print_usage("comando desconhecido");
}

int AttitudeMonitor::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lab 3A do treinamento PX4: lê vehicle_attitude e imprime roll, pitch e yaw em graus.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("attitude_monitor", "treinamento");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_FLOAT('r', 2.f, 0.1f, 50.f, "Taxa de impressão [Hz]", true);
	PRINT_MODULE_USAGE_COMMAND_DESCR("quiet", "Para de imprimir a cada ciclo");
	PRINT_MODULE_USAGE_COMMAND_DESCR("verbose", "Volta a imprimir a cada ciclo");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int attitude_monitor_main(int argc, char *argv[])
{
	return AttitudeMonitor::main(argc, argv);
}
