/****************************************************************************
 * Treinamento PX4 - Lab 4A: guardião de inclinação
 * GABARITO
 *
 * Lógica pura (sem uORB, sem PX4): recebe tempo, inclinação e estado do
 * veículo e decide quando disparar o pouso. Por não depender do PX4, esta
 * classe pode ser testada com testes unitários (lab 5A).
 *
 * Máquina de estados:
 *
 *   Idle ──(armado e no ar)──> Monitoring
 *   Monitoring ──(tilt > limite)──> Exceeding   (guarda o instante)
 *   Exceeding ──(tilt < limite - histerese)──> Monitoring
 *   Exceeding ──(tempo acima do limite >= hold_time)──> Triggered (dispara 1x)
 *   qualquer estado ──(desarmou)──> Idle
 *   Monitoring/Exceeding ──(pousou)──> Idle
 *   Triggered só sai ao desarmar.
 ****************************************************************************/

#pragma once

#include <stdint.h>

class TiltGuardLogic
{
public:
	enum class State : uint8_t {
		Idle = 0,
		Monitoring,
		Exceeding,
		Triggered,
	};

	/**
	 * @param limit_rad       inclinação máxima permitida [rad]
	 * @param hysteresis_rad  quanto abaixo do limite é preciso voltar para "rearmar" [rad]
	 * @param hold_time_us    tempo contínuo acima do limite antes de disparar [us]
	 */
	void configure(float limit_rad, float hysteresis_rad, uint64_t hold_time_us)
	{
		_limit = limit_rad;
		_hysteresis = hysteresis_rad;
		_hold_time = hold_time_us;
	}

	/**
	 * Avança a máquina de estados.
	 * @return true exatamente uma vez, no ciclo em que o guardião dispara.
	 */
	bool update(uint64_t now_us, float tilt_rad, bool armed, bool in_air)
	{
		if (!armed) {
			_state = State::Idle;
			return false;
		}

		switch (_state) {
		case State::Idle:
			if (in_air) {
				_state = State::Monitoring;
			}

			break;

		case State::Monitoring:
			if (!in_air) {
				_state = State::Idle;

			} else if (tilt_rad > _limit) {
				_state = State::Exceeding;
				_exceed_start = now_us;
			}

			break;

		case State::Exceeding:
			if (!in_air) {
				_state = State::Idle;

			} else if (tilt_rad < _limit - _hysteresis) {
				_state = State::Monitoring;

			} else if (now_us - _exceed_start >= _hold_time) {
				_state = State::Triggered;
				return true;
			}

			break;

		case State::Triggered:
			// fica aqui até desarmar (tratado no início)
			break;
		}

		return false;
	}

	State state() const { return _state; }

	static const char *state_name(State s)
	{
		switch (s) {
		case State::Idle: return "Idle";

		case State::Monitoring: return "Monitoring";

		case State::Exceeding: return "Exceeding";

		case State::Triggered: return "Triggered";
		}

		return "?";
	}

private:
	State _state{State::Idle};

	float _limit{0.5f};		// ~30 graus
	float _hysteresis{0.035f};	// ~2 graus
	uint64_t _hold_time{500000};	// 0.5 s
	uint64_t _exceed_start{0};
};
