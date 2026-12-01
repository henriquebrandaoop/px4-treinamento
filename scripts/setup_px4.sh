#!/usr/bin/env bash
# Treinamento PX4 - prepara o PX4-Autopilot na versão fixada do treinamento.
#
# Uso:
#   ./scripts/setup_px4.sh            # clona (ou ajusta) ~/PX4-Autopilot
#   ./scripts/setup_px4.sh --deps     # idem + roda Tools/setup/ubuntu.sh
#   PX4_DIR=/outro/caminho ./scripts/setup_px4.sh
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PX4_VERSION="$(cat "$REPO_DIR/PX4_VERSION")"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"

echo ">> versão do treinamento: $PX4_VERSION"
echo ">> PX4 em: $PX4_DIR"

if [ ! -d "$PX4_DIR/.git" ]; then
	git clone --branch "$PX4_VERSION" --recursive https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR"
else
	echo ">> repositório já existe: indo para a tag $PX4_VERSION"
	git -C "$PX4_DIR" fetch --tags
	git -C "$PX4_DIR" checkout "$PX4_VERSION"
	git -C "$PX4_DIR" submodule sync --recursive
	git -C "$PX4_DIR" submodule update --init --recursive
fi

# Patch do treinamento: faz o logger gravar o tópico tilt_status (lab 3B)
PATCH="$REPO_DIR/px4_patches/0001-logger-registra-tilt_status.patch"
if git -C "$PX4_DIR" apply --check "$PATCH" 2>/dev/null; then
	git -C "$PX4_DIR" apply "$PATCH"
	echo ">> patch do logger aplicado"
else
	echo ">> patch do logger já aplicado (ou não se aplica): seguindo"
fi

if [ "${1:-}" = "--deps" ]; then
	bash "$PX4_DIR/Tools/setup/ubuntu.sh"
	echo ">> dependências instaladas. Faça logout/login (ou reinicie) antes de compilar."
fi

echo ">> pronto. Teste com: ./scripts/build.sh labs sih"
