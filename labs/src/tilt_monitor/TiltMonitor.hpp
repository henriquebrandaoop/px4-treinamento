/****************************************************************************
 * Treinamento PX4 - Lab 3D: avisos para o operador
 * GABARITO
 *
 * Evolução do lab 3C: quando a inclinação passa de TRN_TILT_WARN, o módulo
 * manda uma mensagem que aparece no QGroundControl (MAVLink STATUSTEXT).
 * Usa histerese para não ficar "piscando" perto do limite.
 ****************************************************************************/

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <lib/systemlib/mavlink_log.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tilt_status.h>		// gerado a partir de msg/TiltStatus.msg
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class TiltMonitor : public ModuleBase<TiltMonitor>, public ModuleParams, public px4::ScheduledWorkItem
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

	/** lê os parâmetros de novo se alguém mudou algum */
	void parameters_update(bool force = false);

	// Assinaturas
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Publicação do nosso tópico
	uORB::Publication<tilt_status_s> _tilt_status_pub{ORB_ID(tilt_status)};

	// Contadores de desempenho: veja com "tilt_monitor status" ou "perf"
	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};

	tilt_status_s _status{};		// último estado publicado
	hrt_abstime _last_run{0};		// para calcular dt

	// Canal de mensagens para a estação de solo (tópico mavlink_log)
	orb_advert_t _mavlink_log_pub{nullptr};
	hrt_abstime _last_warning{0};		// para não inundar o QGC

	static constexpr float HYSTERESIS_DEG{2.f};		// histerese do aviso
	static constexpr hrt_abstime WARNING_INTERVAL{5_s};	// intervalo mínimo entre avisos

	// Parâmetros. O nome do membro é livre; o tipo amarra ao parâmetro TRN_TILT_WARN.
	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::TRN_TILT_WARN>) _param_trn_tilt_warn
	)
};
