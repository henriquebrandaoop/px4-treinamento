#!/usr/bin/env bash
# Treinamento PX4 - prepara o PX4-Autopilot, que fica dentro deste repositório
# como submódulo, fixado no commit da versão do treinamento (arquivo PX4_VERSION).
#
# Uso:
#   ./scripts/setup_px4.sh            # baixa/atualiza o submódulo e aplica o patch
#   ./scripts/setup_px4.sh --deps     # idem + roda Tools/setup/ubuntu.sh
#
# Pode rodar quantas vezes quiser: se o submódulo já estiver baixado, ele só
# confere a versão e o patch. Rode de novo depois de um "git pull" que mude a
# versão do PX4.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PX4_VERSION="$(cat "$REPO_DIR/PX4_VERSION")"
PX4_DIR="$REPO_DIR/PX4-Autopilot"
PATCH="$REPO_DIR/px4_patches/0001-logger-registra-tilt_status.patch"

echo ">> versão do treinamento: $PX4_VERSION"
echo ">> PX4 em: $PX4_DIR (submódulo)"

# Se o patch já estiver aplicado, desfaz antes de mexer no submódulo, para o
# checkout de outro commit não travar com arquivo modificado.
if [ -e "$PX4_DIR/.git" ] && git -C "$PX4_DIR" apply -R --check "$PATCH" 2>/dev/null; then
	git -C "$PX4_DIR" apply -R "$PATCH"
fi

# Baixa o PX4 no commit registrado neste repositório, com os submódulos dele.
# Na primeira vez demora (alguns GB). Não use --depth/--shallow: o build do PX4
# precisa das tags do git para descobrir a versão.
git -C "$REPO_DIR" submodule sync --recursive
git -C "$REPO_DIR" submodule update --init --recursive PX4-Autopilot

# Confere se o commit do submódulo é mesmo a tag do PX4_VERSION.
TAG_ATUAL="$(git -C "$PX4_DIR" describe --tags --exact-match 2>/dev/null || echo '?')"
if [ "$TAG_ATUAL" != "$PX4_VERSION" ]; then
	echo "aviso: o submódulo está em '$TAG_ATUAL', mas PX4_VERSION diz '$PX4_VERSION'." >&2
	echo "       Se você não mexeu de propósito, rode: git submodule update --init --recursive" >&2
fi

# Patch do treinamento: faz o logger gravar o tópico tilt_status (lab 3B)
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
