# px4-treinamento

Código de apoio do treinamento de desenvolvimento em PX4 Autopilot e Pixhawk.
O material teórico, o passo a passo de cada lab e os gabaritos comentados estão no Notion
(página **Trilhas de Aprendizagem**). Este repositório traz o código: o ponto de partida
de cada lab (na `main`) e a solução de referência (uma branch por lab).

Versão do PX4 usada em todo o treinamento: veja o arquivo `PX4_VERSION` (hoje, **v1.17.0**).
O PX4 vem junto, como submódulo na pasta `PX4-Autopilot/`, já fixado nessa versão.

## Como o repositório funciona

Os módulos do treinamento ficam **fora** do código do PX4. O PX4 tem um mecanismo
para isso, o `EXTERNAL_MODULES_LOCATION`: você aponta para uma pasta que tenha `src/` e
`msg/` e o build inclui os módulos e mensagens dela como se fossem nativos. Assim você
não suja o repositório do PX4 e pode trocar entre o seu código e o gabarito com um comando.

O próprio PX4 fica dentro deste repositório como **submódulo** git (`PX4-Autopilot/`),
apontando para o commit da versão do treinamento. Um único clone traz tudo, e ninguém
compila com uma versão diferente por engano.

```
px4-treinamento/                (branch main)
├── PX4_VERSION                 versão fixada do PX4 (tag do git)
├── PX4-Autopilot/              o PX4, como submódulo (não edite aqui dentro)
├── scripts/
│   ├── setup_px4.sh            baixa o submódulo do PX4 e aplica o patch
│   ├── build.sh                compila/roda o PX4 com uma árvore de módulos externos
│   ├── novo_lab.sh             traz a solução de um lab para labs/ (para quem ficou para trás)
│   └── lib_gabarito.sh         funções usadas pelos dois scripts acima
├── px4_patches/
│   └── 0001-logger-registra-tilt_status.patch   faz o logger gravar o tópico do lab 3B
└── labs/                       SEU CÓDIGO: ponto de partida de todos os labs (com TODOs)
    ├── src/CMakeLists.txt      quais módulos entram no build (descomente a cada lab)
    ├── src/attitude_monitor/   lab 3A
    ├── src/tilt_monitor/       labs 3B, 3C, 3D (o mesmo módulo evolui)
    ├── src/tilt_guard/         labs 4A e 5A
    ├── src/geofence_cyl/       lab 4B
    ├── src/auto_hop/           lab 4C
    ├── msg/CMakeLists.txt      mensagens uORB próprias (TiltStatus.msg entra no lab 3B)
    └── tools/lab2b_analise_log/analisa_log.py   lab 2B (Python + pyulog)
```

## Gabaritos

Cada solução fica numa branch própria, que é a `main` com aquele lab resolvido dentro de
`labs/`:

| Branch | Lab |
| --- | --- |
| `gabarito/lab2b` | script de análise de log |
| `gabarito/lab3a` | attitude_monitor |
| `gabarito/lab3b`, `gabarito/lab3c`, `gabarito/lab3d` | tilt_monitor (cada etapa) |
| `gabarito/lab4a` | tilt_guard (com o tilt_monitor) |
| `gabarito/lab4b` | geofence_cyl |
| `gabarito/lab4c` | auto_hop |
| `gabarito/lab5a` | tilt_guard + teste unitário |

Para ver só o que a solução mudou em relação ao ponto de partida, compare no GitHub
(`main...gabarito/lab4a`) ou no terminal:

```bash
git diff main origin/gabarito/lab4a -- labs/
```

## Primeiros passos

```bash
# 1. clone este repositório já com o PX4 dentro (demora: são alguns GB)
git clone --recursive https://github.com/henriquebrandaoop/px4-treinamento.git ~/px4-treinamento
cd ~/px4-treinamento

# 2. aplique o patch do treinamento e instale as dependências (--deps só na primeira vez)
./scripts/setup_px4.sh --deps

# 3. compile e rode com o simulador leve (SIH, sem Gazebo)
./scripts/build.sh labs sih

# no shell do PX4 (pxh>):
attitude_monitor start
```

Para usar o Gazebo em vez do SIH: `./scripts/build.sh labs gz`.
O QGroundControl conecta sozinho nos dois casos (UDP 14550).

Clonou sem o `--recursive`? Sem problema: o `setup_px4.sh` baixa o submódulo.
Não use `--depth` nem `--shallow-submodules`: o build do PX4 precisa das tags do git.

### Cuidados com o submódulo

- Não edite nem faça commit dentro de `PX4-Autopilot/`. Todo o seu código fica em `labs/`.
  A única alteração no PX4 é o patch de `px4_patches/`, aplicado pelo `setup_px4.sh`.
- Depois de um `git pull` que mude a versão do PX4, rode `./scripts/setup_px4.sh` de novo.
- `make clean` e `make distclean` dentro de `PX4-Autopilot/` só afetam o PX4; seus labs
  ficam fora dele. Depois de um `distclean`, rode o `setup_px4.sh` para baixar os
  submódulos do PX4 e reaplicar o patch.

## Rodando um gabarito

```bash
./scripts/build.sh gabarito/lab4a sih
# pxh> tilt_monitor start
# pxh> tilt_guard start
```

O script lê a solução direto da branch `gabarito/lab4a` (extrai para `.gabarito/`, que o
git ignora), então você não precisa trocar de branch nem guardar o seu código antes.
Trocar de árvore (labs ↔ gabarito) recompila as mensagens uORB. O primeiro build depois
da troca demora alguns minutos; os seguintes são rápidos.

## Ficou para trás num lab?

```bash
./scripts/novo_lab.sh lab3b
```

Copia para `labs/` os arquivos que a solução do lab mudou (com backup do que você tinha em
`labs/_backup_<data>/`). As listas `labs/src/CMakeLists.txt` e `labs/msg/CMakeLists.txt`
continuam as suas; o script mostra como elas estão no gabarito para você conferir.

## Testes unitários (lab 5A)

```bash
TESTFILTER=TiltGuardLogic ./scripts/build.sh labs tests
```

O primeiro `make tests` compila o alvo de testes inteiro do PX4 (bem demorado). Depois,
para recompilar e rodar só o seu teste:

```bash
cd ~/px4-treinamento/PX4-Autopilot
cmake --build build/px4_sitl_test --target unit-TiltGuardLogic
./build/px4_sitl_test/unit-TiltGuardLogic
```

## Pixhawk

```bash
./scripts/build.sh labs v6c          # Pixhawk 6C / 6C Mini
./scripts/build.sh labs v6c-upload   # compila e grava (feche o QGC antes)
```

Na placa, os módulos do treinamento não iniciam sozinhos. Para iniciar no boot, crie no
cartão SD o arquivo `etc/extras.txt` com os comandos (um por linha), por exemplo:

```
tilt_monitor start
tilt_guard start
```

## Regras que valem para todos os módulos

- Teste sempre no SITL antes da placa. Na bancada, **sem hélices**.
- Módulos externos não podem usar `DEPENDS` com bibliotecas internas do PX4
  (ex.: `px4_work_queue`): elas ainda não existem quando o CMake lê os módulos externos.
  O binário final já linka tudo.
- Parâmetros do treinamento começam com `TRN_` e são declarados no `module.yaml` de cada módulo.
