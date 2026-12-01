#!/usr/bin/env python3
"""
Treinamento PX4 - Lab 2B: análise de log ULog com pyulog
PONTO DE PARTIDA: complete as funções marcadas com TODO

Uso:
    python3 analisa_log.py LOG.ulg --listar
    python3 analisa_log.py LOG.ulg --csv vehicle_attitude [--saida atitude.csv]
    python3 analisa_log.py LOG.ulg --eixo roll [--plot roll.png]

Dependências: pip install pyulog numpy matplotlib
"""

import argparse
import csv
import math
import sys

import numpy as np
from pyulog import ULog


# ---------------------------------------------------------------------------
# Leitura
# ---------------------------------------------------------------------------

def carrega(caminho, topicos=None):
    """Abre o log. Se 'topicos' for dado, só carrega esses (mais rápido)."""
    return ULog(caminho, topicos)


def dataset(ulog, nome, instancia=0):
    """Retorna o dataset de um tópico ou None se não existir no log."""
    for d in ulog.data_list:
        if d.name == nome and d.multi_id == instancia:
            return d
    return None


def listar(ulog):
    """Imprime os tópicos do log, número de amostras e taxa média."""
    print(f"{'tópico':40s} {'inst':>4s} {'amostras':>9s} {'taxa [Hz]':>10s}")
    for d in sorted(ulog.data_list, key=lambda x: (x.name, x.multi_id)):
        t = d.data['timestamp']
        n = len(t)
        taxa = (n - 1) / ((t[-1] - t[0]) * 1e-6) if n > 1 and t[-1] > t[0] else 0.0
        print(f"{d.name:40s} {d.multi_id:4d} {n:9d} {taxa:10.1f}")


def exporta_csv(ulog, topico, saida):
    """Exporta todos os campos de um tópico para CSV (tempo em segundos)."""
    d = dataset(ulog, topico)
    if d is None:
        sys.exit(f"tópico '{topico}' não está no log (use --listar)")

    campos = list(d.data.keys())
    t0 = ulog.start_timestamp
    with open(saida, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s'] + campos)
        for i in range(len(d.data['timestamp'])):
            linha = [(d.data['timestamp'][i] - t0) * 1e-6] + [d.data[c][i] for c in campos]
            w.writerow(linha)
    print(f"{len(d.data['timestamp'])} linhas escritas em {saida}")


# ---------------------------------------------------------------------------
# Matemática
# ---------------------------------------------------------------------------

def quat_para_euler(w, x, y, z):
    """Quaternion (Hamilton, w primeiro) -> roll, pitch, yaw [rad].
    Funciona com escalares ou arrays numpy."""
    # TODO: implemente as fórmulas de conversão (use np.arctan2 e np.arcsin).
    #   roll  = atan2(2(wx + yz), 1 - 2(x² + y²))
    #   pitch = asin(2(wy - zx))        (limite o argumento a [-1, 1] com np.clip)
    #   yaw   = atan2(2(wz + xy), 1 - 2(y² + z²))
    raise NotImplementedError("quat_para_euler")


def angulo_do_topico(d, prefixo, eixo):
    """Extrai roll/pitch/yaw de um dataset que tem quaternion em <prefixo>[0..3]."""
    q = [d.data[f'{prefixo}[{i}]'] for i in range(4)]
    roll, pitch, yaw = quat_para_euler(*q)
    return {'roll': roll, 'pitch': pitch, 'yaw': yaw}[eixo]


def metricas_degrau(t, sp, med):
    """Acha o maior 'degrau' do setpoint e mede a resposta.

    Retorna dict com: inicio [s], amplitude [graus], subida_10_90 [s],
    overshoot [%]. Retorna None quando não dá para medir.
    """
    # TODO (desafio): implemente.
    #  1. ache o instante i0 em que o setpoint muda mais em 100 ms
    #  2. valor antes = média do setpoint nos 0.2 s antes de i0;
    #     valor alvo  = média entre 0.5 s e 1.5 s depois de i0
    #  3. normalize a resposta medida: 0 = valor antes, 1 = valor alvo
    #  4. tempo de subida = t(90%) - t(10%); overshoot = (pico - 1) * 100
    return None


def analisa_eixo(ulog, eixo, png=None):
    att = dataset(ulog, 'vehicle_attitude')
    sp = dataset(ulog, 'vehicle_attitude_setpoint')
    if att is None or sp is None:
        sys.exit("o log precisa ter vehicle_attitude e vehicle_attitude_setpoint")

    t0 = ulog.start_timestamp
    t = (att.data['timestamp'] - t0) * 1e-6
    med = angulo_do_topico(att, 'q', eixo)

    t_sp = (sp.data['timestamp'] - t0) * 1e-6
    ang_sp = angulo_do_topico(sp, 'q_d', eixo)

    # O setpoint só é publicado em voo e numa taxa diferente: interpolamos
    # no tempo da atitude e ficamos só com o trecho em que ele existe.
    dentro = (t >= t_sp[0]) & (t <= t_sp[-1])
    t, med = t[dentro], med[dentro]
    sp_i = np.interp(t, t_sp, ang_sp)

    erro = np.degrees(sp_i - med)
    print(f"Eixo: {eixo}")
    print(f"  trecho analisado: {t[0]:.1f} s a {t[-1]:.1f} s ({len(t)} amostras)")
    # TODO: imprima o erro RMS e o erro máximo (em módulo), em graus.

    m = metricas_degrau(t, sp_i, med)
    if m is None:
        print("  nenhum degrau claro no setpoint (faça manobras mais bruscas)")
    else:
        print(f"  maior degrau: {m['amplitude']:+.1f} graus em t = {m['inicio']:.1f} s")
        sub = f"{m['subida_10_90'] * 1000:.0f} ms" if m['subida_10_90'] is not None else "n/d"
        print(f"  tempo de subida (10-90%): {sub}")
        print(f"  overshoot: {m['overshoot']:.1f} %")

    if png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
        ax[0].plot(t, np.degrees(sp_i), label=f'{eixo} setpoint')
        ax[0].plot(t, np.degrees(med), label=f'{eixo} medido')
        ax[0].set_ylabel('graus')
        ax[0].legend()
        ax[0].grid(True)
        ax[1].plot(t, erro, color='tab:red')
        ax[1].set_ylabel('erro [graus]')
        ax[1].set_xlabel('tempo [s]')
        ax[1].grid(True)
        fig.tight_layout()
        fig.savefig(png, dpi=120)
        print(f"  gráfico salvo em {png}")


# ---------------------------------------------------------------------------

def main():
    p = argparse.ArgumentParser(description="Análise de log ULog (treinamento PX4)")
    p.add_argument('log', help='arquivo .ulg')
    p.add_argument('--listar', action='store_true', help='lista os tópicos do log')
    p.add_argument('--csv', metavar='TOPICO', help='exporta um tópico para CSV')
    p.add_argument('--saida', help='nome do CSV (padrão: <topico>.csv)')
    p.add_argument('--eixo', choices=['roll', 'pitch', 'yaw'], help='compara setpoint x medido')
    p.add_argument('--plot', metavar='PNG', help='salva gráfico (com --eixo)')
    a = p.parse_args()

    if a.listar:
        listar(carrega(a.log))
    elif a.csv:
        exporta_csv(carrega(a.log, [a.csv]), a.csv, a.saida or f'{a.csv}.csv')
    elif a.eixo:
        analisa_eixo(carrega(a.log, ['vehicle_attitude', 'vehicle_attitude_setpoint']), a.eixo, a.plot)
    else:
        p.print_help()


if __name__ == '__main__':
    main()
