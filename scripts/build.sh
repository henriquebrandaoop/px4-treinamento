#!/usr/bin/env bash
# Treinamento PX4 - compila o PX4 com uma árvore de módulos externos.
#
# Uso: ./scripts/build.sh <arvore> [alvo]
#
#   arvore   pasta com src/ e msg/ dos módulos externos:
#              labs                  -> seu código (ponto de partida dos labs)
#              gabarito/lab3a ...    -> solução de referência (lida da branch
#                                       gabarito/lab3a, sem trocar a sua branch)
#   alvo     sitl     só compila o SITL (padrão)
#            sih      compila e roda o SITL com o simulador SIH (sem Gazebo, leve)
#            gz       compila e roda o SITL com Gazebo (x500)
#            v6c      compila para Pixhawk 6C / 6C Mini (px4_fmu-v6c_default)
#            v6x      compila para Pixhawk 6X (px4_fmu-v6x_default)
#            v6c-upload / v6x-upload   compila e grava na placa (USB, QGC fechado)
#            tests    compila e roda os testes unitários (TESTFILTER=TiltGuardLogic)
#
# Exemplos:
#   ./scripts/build.sh labs sih
#   ./scripts/build.sh gabarito/lab4a gz
#   TESTFILTER=TiltGuardLogic ./scripts/build.sh labs tests
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR="$REPO_DIR/PX4-Autopilot"
if [ ! -f "$PX4_DIR/Makefile" ]; then
	echo "erro: o PX4 ainda não foi baixado. Rode antes: ./scripts/setup_px4.sh" >&2
	exit 1
fi
ARVORE="${1:?informe a árvore: labs ou gabarito/labXX}"
ALVO="${2:-sitl}"

case "$ARVORE" in
	gabarito/*)
		source "$REPO_DIR/scripts/lib_gabarito.sh"
		EXT="$(gabarito_extrai "$(gabarito_nome "$ARVORE")")"
		;;
	*)
		EXT="$(cd "$REPO_DIR/$ARVORE" && pwd)"
		;;
esac
if [ ! -f "$EXT/src/CMakeLists.txt" ] || [ ! -f "$EXT/msg/CMakeLists.txt" ]; then
	echo "erro: $EXT precisa ter src/CMakeLists.txt e msg/CMakeLists.txt" >&2
	exit 1
fi

echo ">> módulos externos: $EXT"
cd "$PX4_DIR"

case "$ALVO" in
	sitl)        make px4_sitl_default EXTERNAL_MODULES_LOCATION="$EXT" ;;
	sih)         make px4_sitl_default sihsim_quadx EXTERNAL_MODULES_LOCATION="$EXT" ;;
	gz)          make px4_sitl_default gz_x500 EXTERNAL_MODULES_LOCATION="$EXT" ;;
	v6c)         make px4_fmu-v6c_default EXTERNAL_MODULES_LOCATION="$EXT" ;;
	v6x)         make px4_fmu-v6x_default EXTERNAL_MODULES_LOCATION="$EXT" ;;
	v6c-upload)  make px4_fmu-v6c_default upload EXTERNAL_MODULES_LOCATION="$EXT" ;;
	v6x-upload)  make px4_fmu-v6x_default upload EXTERNAL_MODULES_LOCATION="$EXT" ;;
	tests)       make tests TESTFILTER="${TESTFILTER:-TiltGuardLogic}" EXTERNAL_MODULES_LOCATION="$EXT" ;;
	*)           echo "alvo desconhecido: $ALVO" >&2; exit 1 ;;
esac
