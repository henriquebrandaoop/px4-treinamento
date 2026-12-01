/****************************************************************************
 * Treinamento PX4 - Lab 3B: monitor de inclinação em work queue
 * PONTO DE PARTIDA
 *
 * Antes de compilar este módulo:
 *   1. crie msg/TiltStatus.msg (veja a página do lab no Notion)
 *   2. adicione TiltStatus.msg em msg/CMakeLists.txt
 *   3. descomente tilt_monitor em src/CMakeLists.txt
 *
 * Os labs 3C e 3D evoluem ESTE MESMO módulo (parâmetros e avisos).
 ****************************************************************************/

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/tilt_status.h>		// gerado a partir de msg/TiltStatus.msg
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class TiltMonitor : public ModuleBase<TiltMonitor>, public px4::ScheduledWorkItem
{
public:
	TiltMonitor();
	~TiltMonitor() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	/** chamado pela work queue a cada ciclo */
	void Run() override;

	// Assinaturas
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	// TODO: assinatura de vehicle_land_detected

	// TODO: publicação do tópico tilt_status
	//       uORB::Publication<tilt_status_s> _tilt_status_pub{ORB_ID(tilt_status)};

	// Contadores de desempenho: veja com "tilt_monitor status" ou "perf"
	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};

	tilt_status_s _status{};		// último estado calculado
	hrt_abstime _last_run{0};		// para calcular dt
};
