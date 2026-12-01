/****************************************************************************
 * Treinamento PX4 - Lab 4A: guardião de inclinação
 * PONTO DE PARTIDA
 *
 * Assina tilt_status (publicado pelo tilt_monitor) e, se a inclinação ficar
 * acima de TRN_GRD_TILT por mais de TRN_GRD_TIME, manda o veículo pousar
 * publicando um vehicle_command (VEHICLE_CMD_NAV_LAND) para o commander.
 ****************************************************************************/

#pragma once

#include "TiltGuardLogic.hpp"

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/systemlib/mavlink_log.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tilt_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class TiltGuard : public ModuleBase<TiltGuard>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	TiltGuard();
	~TiltGuard() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;
	void parameters_update(bool force = false);

	/** pede ao commander para pousar */
	void send_land_command();

	// Run() é chamado TODA VEZ que tilt_status é publicado (callback)
	uORB::SubscriptionCallbackWorkItem _tilt_status_sub{this, ORB_ID(tilt_status)};

	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};
	orb_advert_t _mavlink_log_pub{nullptr};

	TiltGuardLogic _logic{};
	vehicle_status_s _vehicle_status{};
	tilt_status_s _last_tilt{};
	uint32_t _trigger_count{0};

	DEFINE_PARAMETERS(
		(ParamBool<px4::params::TRN_GRD_EN>) _param_trn_grd_en,
		(ParamFloat<px4::params::TRN_GRD_TILT>) _param_trn_grd_tilt,
		(ParamFloat<px4::params::TRN_GRD_TIME>) _param_trn_grd_time
	)

	static constexpr float HYSTERESIS_DEG{2.f};
};
