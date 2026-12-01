#!/usr/bin/env bash
# Treinamento PX4 - traz a solução de um lab para a sua árvore "labs/",
# para quem ficou para trás e quer seguir para o próximo lab.
#
# A solução vem da branch gabarito/<lab>. São copiados só os arquivos que o
# gabarito mudou em relação à main; as listas labs/src/CMakeLists.txt e
# labs/msg/CMakeLists.txt continuam as suas (o script mostra o que conferir).
# Antes de sobrescrever, faz backup em labs/_backup_<data>/.
#
# Uso: ./scripts/novo_lab.sh lab3b
set -euo pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
source "$REPO_DIR/scripts/lib_gabarito.sh"

LAB="$(gabarito_nome "${1:?informe o lab, ex.: lab3b}")"
REF="$(gabarito_ref "$LAB")"
BASE="$(git -C "$REPO_DIR" merge-base "$REF" "$(main_ref)")"

mapfile -t ARQS < <(git -C "$REPO_DIR" diff --name-only --diff-filter=AM "$BASE" "$REF" -- labs/ \
	| grep -v -E '^labs/(src|msg)/CMakeLists\.txt$' || true)
if [ "${#ARQS[@]}" -eq 0 ]; then
	echo "nada para copiar de gabarito/$LAB" >&2
	exit 1
fi

BK="$REPO_DIR/labs/_backup_$(date +%Y%m%d_%H%M%S)"
for f in "${ARQS[@]}"; do
	if [ -f "$REPO_DIR/$f" ]; then
		mkdir -p "$BK/$(dirname "${f#labs/}")"
		cp "$REPO_DIR/$f" "$BK/${f#labs/}"
	fi
	mkdir -p "$REPO_DIR/$(dirname "$f")"
	git -C "$REPO_DIR" show "$REF:$f" > "$REPO_DIR/$f"
	echo ">> $f <- gabarito/$LAB"
done
[ -d "$BK" ] && echo ">> backup do que existia em: ${BK#$REPO_DIR/}"

for lista in labs/src/CMakeLists.txt labs/msg/CMakeLists.txt; do
	if ! git -C "$REPO_DIR" show "$REF:$lista" | diff -q - "$REPO_DIR/$lista" >/dev/null 2>&1; then
		echo ">> confira $lista. No gabarito ela está assim:"
		git -C "$REPO_DIR" show "$REF:$lista" | grep -v '^#' | sed 's/^/     /'
	fi
done
