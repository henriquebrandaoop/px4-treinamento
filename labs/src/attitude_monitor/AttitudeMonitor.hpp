/****************************************************************************
 * Treinamento PX4 - Lab 3A: monitor de atitude
 * PONTO DE PARTIDA (complete os TODOs no .cpp)
 *
 * Módulo que roda na sua própria task (thread), lê o tópico vehicle_attitude
 * e imprime roll/pitch/yaw em graus numa taxa configurável.
 ****************************************************************************/

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>

#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_attitude.h>

using namespace time_literals;

class AttitudeMonitor : public ModuleBase<AttitudeMonitor>
{
public:
	explicit AttitudeMonitor(float rate_hz);
	~AttitudeMonitor() override = default;

	/** @see ModuleBase: cria a task e chama run() */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase: chamado dentro da nova task para criar o objeto */
	static AttitudeMonitor *instantiate(int argc, char *argv[]);

	/** @see ModuleBase: comandos extras (além de start/stop/status) */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase: laço principal da task */
	void run() override;

	/** @see ModuleBase: o que aparece em "attitude_monitor status" */
	int print_status() override;

private:
	// Assinatura do tópico. Não guarda o dado: é um "número de inscrição".
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};

	matrix::Eulerf _euler{0.f, 0.f, 0.f};	// último roll/pitch/yaw lido [rad]
	hrt_abstime _last_timestamp{0};		// timestamp da última amostra
	uint32_t _samples{0};			// quantas amostras novas já lemos

	float _rate_hz{2.f};			// taxa de impressão
	bool _verbose{true};			// imprime ou não a cada ciclo
};
