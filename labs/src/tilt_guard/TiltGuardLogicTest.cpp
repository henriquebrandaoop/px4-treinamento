/****************************************************************************
 * Treinamento PX4 - Lab 5A: testes unitários do TiltGuardLogic
 * GABARITO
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

TEST_F(TiltGuardLogicTest, AbaixoDoLimiteNaoDispara)
{
	EXPECT_EQ(run(0, 10000 * MS, 29.f * DEG), 0);
	EXPECT_EQ(logic.state(), State::Monitoring);
}

TEST_F(TiltGuardLogicTest, AcimaDoLimitePorMenosQueHoldNaoDispara)
{
	run(0, 100 * MS, 10.f * DEG);				// entra em Monitoring
	EXPECT_EQ(run(120 * MS, 400 * MS, 40.f * DEG), 0);	// 280 ms acima
	EXPECT_EQ(logic.state(), State::Exceeding);
}

TEST_F(TiltGuardLogicTest, AcimaDoLimitePorHoldDisparaUmaVez)
{
	run(0, 100 * MS, 10.f * DEG);
	EXPECT_EQ(run(120 * MS, 2000 * MS, 40.f * DEG), 1);	// dispara uma única vez
	EXPECT_EQ(logic.state(), State::Triggered);
}

TEST_F(TiltGuardLogicTest, DisparaExatamenteNoHoldTime)
{
	logic.update(0, 10.f * DEG, true, true);		// Idle -> Monitoring
	logic.update(1 * MS, 40.f * DEG, true, true);		// -> Exceeding (início = 1 ms)
	EXPECT_FALSE(logic.update(1 * MS + HOLD - 1, 40.f * DEG, true, true));
	EXPECT_TRUE(logic.update(1 * MS + HOLD, 40.f * DEG, true, true));
}

TEST_F(TiltGuardLogicTest, HistereseMantemExceeding)
{
	run(0, 100 * MS, 10.f * DEG);
	run(120 * MS, 200 * MS, 31.f * DEG);			// passou do limite
	run(220 * MS, 300 * MS, 29.f * DEG);			// abaixo do limite, mas dentro da histerese
	EXPECT_EQ(logic.state(), State::Exceeding);
}

TEST_F(TiltGuardLogicTest, VoltarAbaixoDaHistereseRearma)
{
	run(0, 100 * MS, 10.f * DEG);
	run(120 * MS, 300 * MS, 40.f * DEG);			// 180 ms acima
	run(320 * MS, 400 * MS, 20.f * DEG);			// volta bem abaixo
	EXPECT_EQ(logic.state(), State::Monitoring);

	// o tempo acima do limite recomeça do zero
	EXPECT_EQ(run(420 * MS, 800 * MS, 40.f * DEG), 0);	// só 380 ms
	EXPECT_EQ(logic.state(), State::Exceeding);
}

TEST_F(TiltGuardLogicTest, DesarmarResetaDepoisDoDisparo)
{
	run(0, 100 * MS, 10.f * DEG);
	ASSERT_EQ(run(120 * MS, 2000 * MS, 40.f * DEG), 1);

	logic.update(2100 * MS, 0.f, false, false);		// pousou e desarmou
	EXPECT_EQ(logic.state(), State::Idle);

	// novo voo: pode disparar de novo
	run(3000 * MS, 3100 * MS, 10.f * DEG);
	EXPECT_EQ(run(3120 * MS, 5000 * MS, 40.f * DEG), 1);
}

TEST_F(TiltGuardLogicTest, PousarDuranteExceedingVoltaParaIdle)
{
	run(0, 100 * MS, 10.f * DEG);
	run(120 * MS, 200 * MS, 40.f * DEG);
	EXPECT_EQ(logic.state(), State::Exceeding);

	logic.update(220 * MS, 40.f * DEG, true, false);	// tocou o chão
	EXPECT_EQ(logic.state(), State::Idle);
}
