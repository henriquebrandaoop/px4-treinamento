#!/usr/bin/env bash
# Treinamento PX4 - funções compartilhadas pelos scripts que usam os gabaritos.
# Cada solução fica numa branch "gabarito/<lab>" (ex.: gabarito/lab4a), que é a
# main com o lab resolvido dentro de labs/. Nada aqui troca a sua branch atual:
# os arquivos são lidos direto do git.

# Normaliza "lab4a", "gabarito/lab4a" ou "4a" para "lab4a".
gabarito_nome() {
	local lab="${1#gabarito/}"
	lab="${lab#lab}"
	echo "lab$lab"
}

# Devolve a referência git da branch do gabarito (atualiza do GitHub se der).
gabarito_ref() {
	local lab="$1"
	git -C "$REPO_DIR" fetch -q origin \
		"+refs/heads/gabarito/$lab:refs/remotes/origin/gabarito/$lab" 2>/dev/null || true
	local r
	for r in "origin/gabarito/$lab" "gabarito/$lab"; do
		if git -C "$REPO_DIR" rev-parse --verify -q "$r^{commit}" >/dev/null; then
			echo "$r"
			return 0
		fi
	done
	echo "erro: branch gabarito/$lab não encontrada." >&2
	echo "      branches disponíveis: git branch -r --list 'origin/gabarito/*'" >&2
	return 1
}

# Referência da main (para saber o que o gabarito mudou).
main_ref() {
	local r
	for r in origin/main main; do
		if git -C "$REPO_DIR" rev-parse --verify -q "$r^{commit}" >/dev/null; then
			echo "$r"
			return 0
		fi
	done
	echo "erro: branch main não encontrada" >&2
	return 1
}

# Extrai labs/ da branch do gabarito para .gabarito/<lab>/ e imprime o caminho.
# Só extrai de novo quando a branch muda, para não forçar recompilação.
gabarito_extrai() {
	local lab="$1" ref commit dst
	ref="$(gabarito_ref "$lab")" || return 1
	commit="$(git -C "$REPO_DIR" rev-parse "$ref^{commit}")"
	dst="$REPO_DIR/.gabarito/$lab"
	if [ "$(cat "$dst/.commit" 2>/dev/null)" != "$commit" ]; then
		rm -rf "$dst"
		mkdir -p "$dst"
		git -C "$REPO_DIR" archive "$commit" labs | tar -x -C "$dst"
		echo "$commit" > "$dst/.commit"
	fi
	echo "$dst/labs"
}
