/****************************************************************************
 * Treinamento PX4 - Lab 3A: monitor de atitude
 * PONTO DE PARTIDA
 *
 * O esqueleto já compila e o módulo já inicia/para. Seu trabalho é preencher
 * os TODOs. Procure por "TODO" neste arquivo.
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
		(void)att;	// remova esta linha quando usar 'att'

		// TODO 1: leia o tópico com _vehicle_attitude_sub.update(&att).
		//         update() só retorna true se chegou uma amostra nova.
		if (false /* troque pela chamada de update() */) {

			// TODO 2: monte um matrix::Quatf a partir de att.q e converta para
			//         matrix::Eulerf, guardando em _euler.
			//         Dica: matrix::Quatf q(att.q);  _euler = matrix::Eulerf(q);

			// TODO 3: guarde att.timestamp em _last_timestamp e incremente _samples.

			if (_verbose) {
				// TODO 4: imprima roll, pitch e yaw em GRAUS com PX4_INFO.
				//         _euler.phi() = roll, theta() = pitch, psi() = yaw (em rad).
				//         math::degrees() converte. Em PX4_INFO, floats precisam
				//         de cast para (double).
			}
		}

		px4_usleep(period_us);
	}
}

int AttitudeMonitor::print_status()
{
	PX4_INFO("taxa: %.1f Hz | amostras lidas: %" PRIu32 " | impressão: %s",
		 (double)_rate_hz, _samples, _verbose ? "ligada" : "desligada");

	// TODO 5 (opcional): se já houver amostra (_last_timestamp > 0), mostre há
	//         quanto tempo ela chegou (hrt_elapsed_time) e os ângulos em graus.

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

	// TODO 6: recuse taxas fora de [0.1, 50] Hz (print_usage + return nullptr).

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

	// TODO 7: implemente os comandos "quiet" e "verbose", que mudam
	//         get_instance()->_verbose. Use strcmp(argv[0], "quiet").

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
