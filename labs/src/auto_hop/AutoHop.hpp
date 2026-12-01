/****************************************************************************
 * Treinamento PX4 - Lab 4C: salto automático ("auto hop")
 * PONTO DE PARTIDA
 *
 * Com o comando "auto_hop go" o módulo faz sozinho:
 *   decolar até TRN_HOP_ALT -> pairar TRN_HOP_TIME segundos -> pousar.
 *
 * Tudo é feito publicando vehicle_command para o commander e verificando a
 * resposta (vehicle_command_ack) e o estado do veículo. Se o piloto trocar de
 * modo no meio, o módulo desiste e devolve o controle.
 ****************************************************************************/

#pragma once

#include <px4_platform_common/atomic.h>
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
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class AutoHop : public ModuleBase<AutoHop>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	AutoHop();
	~AutoHop() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	enum class State : uint8_t {
		Idle,
		WaitTakeoffAck,		// mandou NAV_TAKEOFF, esperando o commander aceitar
		WaitArmed,		// mandou ARM, esperando armar
		Climbing,		// subindo até TRN_HOP_ALT
		Hovering,		// pairando TRN_HOP_TIME segundos
		Landing,		// mandou NAV_LAND, esperando desarmar
	};

	static const char *state_name(State s);

	void Run() override;
	void parameters_update(bool force = false);

	void send_vehicle_command(uint32_t command, float param1 = NAN, float param7 = NAN);
	void set_state(State s);
	void finish(const char *reason);	// volta para Idle avisando o motivo

	/** true se chegou ack do último comando; result recebe o resultado */
	bool check_ack(uint8_t &result);

	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _home_position_sub{ORB_ID(home_position)};
	uORB::Subscription _vehicle_command_ack_sub{ORB_ID(vehicle_command_ack)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};
	orb_advert_t _mavlink_log_pub{nullptr};

	vehicle_status_s _vehicle_status{};
	vehicle_local_position_s _lpos{};
	home_position_s _home{};
	bool _landed{true};

	State _state{State::Idle};
	hrt_abstime _state_entered{0};
	uint32_t _pending_command{0};	// último comando enviado, para casar com o ack

	// Pedidos vindos do shell ("auto_hop go" / "auto_hop abort"). São atômicos
	// porque o shell roda em outra thread, diferente da work queue.
	px4::atomic_bool _go_requested{false};
	px4::atomic_bool _abort_requested{false};

	static constexpr hrt_abstime ACK_TIMEOUT{1_s};
	static constexpr hrt_abstime ARM_TIMEOUT{3_s};
	static constexpr hrt_abstime CLIMB_TIMEOUT{30_s};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::TRN_HOP_ALT>) _param_trn_hop_alt,
		(ParamFloat<px4::params::TRN_HOP_TIME>) _param_trn_hop_time
	)
};
