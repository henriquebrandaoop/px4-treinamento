/****************************************************************************
 * Treinamento PX4 - Lab 5A: testes unitários do TiltGuardLogic
 * PONTO DE PARTIDA: dois testes prontos de exemplo; escreva os demais
 *
 * Rodar:  make tests TESTFILTER=TiltGuardLogic EXTERNAL_MODULES_LOCATION=<arvore>
 ****************************************************************************/

#include <gtest/gtest.h>

#include "TiltGuardLogic.hpp"

namespace
{
constexpr float DEG = 0.017453292f;		// 1 grau em rad
constexpr uint64_t MS = 1000;			// 1 ms em us
constexpr float LIMIT = 30.f * DEG;
constexpr float HYST = 2.f * DEG;
constexpr uint64_t HOLD = 500 * MS;
}

class TiltGuardLogicTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		logic.configure(LIMIT, HYST, HOLD);
	}

	// Simula a chegada de amostras a 50 Hz entre t0 e t1 com a mesma inclinação.
	// Retorna quantas vezes o guardião disparou nesse intervalo.
	int run(uint64_t t0, uint64_t t1, float tilt, bool armed = true, bool in_air = true)
	{
		int triggers = 0;

		for (uint64_t t = t0; t <= t1; t += 20 * MS) {
			triggers += logic.update(t, tilt, armed, in_air) ? 1 : 0;
		}

		return triggers;
	}

	TiltGuardLogic logic;
	using State = TiltGuardLogic::State;
};

TEST_F(TiltGuardLogicTest, ComecaEmIdle)
{
	EXPECT_EQ(logic.state(), State::Idle);
}

TEST_F(TiltGuardLogicTest, DesarmadoNuncaDispara)
{
	EXPECT_EQ(run(0, 5000 * MS, 80.f * DEG, false, true), 0);
	EXPECT_EQ(logic.state(), State::Idle);
}

TEST_F(TiltGuardLogicTest, NoChaoNaoDispara)
{
	// armado mas ainda no chão (ex.: antes da decolagem)
	EXPECT_EQ(run(0, 5000 * MS, 80.f * DEG, true, false), 0);
	EXPECT_EQ(logic.state(), State::Idle);
}

// TODO: escreva os testes abaixo. Cada um vira um TEST_F.
//
//  1. AbaixoDoLimiteNaoDispara: 10 s a 29 graus, armado e no ar -> 0 disparos,
//     estado Monitoring.
//  2. AcimaDoLimitePorMenosQueHoldNaoDispara: 280 ms a 40 graus -> 0 disparos,
//     estado Exceeding.
//  3. AcimaDoLimitePorHoldDisparaUmaVez: 2 s a 40 graus -> exatamente 1 disparo.
//  4. DisparaExatamenteNoHoldTime: use logic.update() direto e confira o
//     instante (HOLD - 1 us não dispara; HOLD dispara).
//  5. HistereseMantemExceeding: passa de 30 e volta para 29 graus -> continua
//     Exceeding.
//  6. VoltarAbaixoDaHistereseRearma: passa do limite, volta para 20 graus ->
//     Monitoring, e o tempo acima do limite recomeça do zero.
//  7. DesarmarResetaDepoisDoDisparo: depois de disparar, desarmar leva a Idle e
//     um novo voo pode disparar de novo.
//  8. PousarDuranteExceedingVoltaParaIdle.
