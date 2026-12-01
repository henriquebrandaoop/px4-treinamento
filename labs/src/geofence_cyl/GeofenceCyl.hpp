/****************************************************************************
 * Treinamento PX4 - Lab 4B: geocerca cilíndrica
 * PONTO DE PARTIDA
 *
 * Define um cilindro centrado no home: raio TRN_GF_RAD e altura TRN_GF_ALT.
 * Se o veículo sair do cilindro em voo, o módulo pede RTL ao commander.
 * Dispara uma vez por voo (rearma ao desarmar).
 *
 * Obs.: o PX4 já tem geocerca própria (parâmetros GF_*). Esta é didática.
 ****************************************************************************/

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/systemlib/mavlink_log.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/home_position.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class GeofenceCyl : public ModuleBase<GeofenceCyl>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	GeofenceCyl();
	~GeofenceCyl() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;
	void parameters_update(bool force = false);
	void send_vehicle_command(uint32_t command);

	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _home_position_sub{ORB_ID(home_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};
	orb_advert_t _mavlink_log_pub{nullptr};

	vehicle_local_position_s _lpos{};
	home_position_s _home{};
	vehicle_status_s _vehicle_status{};
	bool _in_air{false};

	float _horizontal_dist{0.f};	// [m] distância horizontal até o home
	float _height{0.f};		// [m] altura acima do home
	bool _breached{false};		// já disparou neste voo?

	DEFINE_PARAMETERS(
		(ParamBool<px4::params::TRN_GF_EN>) _param_trn_gf_en,
		(ParamFloat<px4::params::TRN_GF_RAD>) _param_trn_gf_rad,
		(ParamFloat<px4::params::TRN_GF_ALT>) _param_trn_gf_alt
	)
};
