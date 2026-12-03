#!/usr/bin/env python3
"""
Registra o teste automático de degraus da bancada bola e viga.

O script abre a porta serial do ESP32, manda "t" (o firmware sorteia as
referências e troca no tempo definido em TESTE_DURACAO_MS), grava até o fim
do teste, calcula as métricas de cada degrau e salva um gráfico.

Instalação (uma vez):
    pip install pyserial numpy matplotlib

Uso:
    python registrar_teste.py                      (porta padrão COM3)
    python registrar_teste.py --porta COM5
    python registrar_teste.py --porta COM5 --nome ensaio_avanco
    python registrar_teste.py --analisar ensaio_avanco_dados.csv     (refaz só a análise)

Feche o SerialPlot (ou outro monitor serial) antes: a porta só abre em um programa.

Arquivos gerados (com o nome escolhido, padrão teste_AAAAMMDD_HHMMSS):
    <nome>_dados.csv      t_s, t_ms, posicao_mm, referencia_mm, angulo_graus, velocidade_mm_s, degrau
    <nome>_metricas.csv   uma linha por degrau
    <nome>_grafico.png    posição x referência e ângulo do servo
"""
import argparse
import csv
import datetime
import math
import os
import re
import sys
import time

COLUNAS = ["t_s", "t_ms", "posicao_mm", "referencia_mm", "angulo_graus", "velocidade_mm_s", "degrau"]
RE_DEGRAU = re.compile(r"#\s*DEGRAU\s+(\d+)\s*/\s*(\d+)")
RE_INICIO = re.compile(r"INICIO DO TESTE:\s*(\d+)\s*degraus de\s*([\d.]+)\s*s")


# ----------------------------------------------------------------------
# Aquisição
# ----------------------------------------------------------------------
def registrar(porta, baud, iniciar, duracao_max):
    try:
        import serial
    except ImportError:
        sys.exit("Falta o pyserial: pip install pyserial")

    try:
        ser = serial.Serial(porta, baud, timeout=0.2)
    except serial.SerialException as erro:
        sys.exit(f"Nao consegui abrir {porta}: {erro}\n"
                 "Confira a porta e feche o SerialPlot/monitor serial.")

    time.sleep(2.0)                 # deixa a placa estabilizar
    ser.reset_input_buffer()
    if iniciar:
        ser.write(b"t\n")
        print(f"# enviado 't' para {porta}: teste iniciado")

    linhas = []
    degrau = 0
    t0_ms = None
    fim = False
    inicio = time.time()
    try:
        while time.time() - inicio < duracao_max:
            bruto = ser.readline()
            if not bruto:
                continue
            texto = bruto.decode("utf-8", errors="ignore").strip()
            if not texto:
                continue

            if texto.startswith("#"):
                print(texto)
                m = RE_DEGRAU.search(texto)
                if m:
                    degrau = int(m.group(1))
                m = RE_INICIO.search(texto)
                if m:
                    # o firmware anuncia nº de degraus e duração: grava até o fim + 30 s de folga
                    previsto = int(m.group(1)) * float(m.group(2)) + 30.0
                    duracao_max = max(duracao_max, time.time() - inicio + previsto)
                    print(f"# gravando ate o fim do teste (~{previsto:.0f} s)")
                if "FIM DO TESTE" in texto or "TESTE CANCELADO" in texto:
                    fim = True
                    fim_em = time.time()
                continue

            partes = texto.split(",")
            if len(partes) < 5:
                continue
            try:
                t_ms, pos, ref, ang, vel = (float(p) for p in partes[:5])
            except ValueError:
                continue
            if t0_ms is None:
                t0_ms = t_ms
            linhas.append([(t_ms - t0_ms) / 1000.0, t_ms, pos, ref, ang, vel, degrau])

            # grava mais 1 s depois do fim para fechar o último degrau
            if fim and time.time() - fim_em > 1.0:
                break
    except KeyboardInterrupt:
        print("\n# interrompido pelo usuario (Ctrl+C): salvando o que foi gravado")
    finally:
        ser.close()

    if not fim:
        print("# aviso: o teste nao terminou (tempo maximo ou Ctrl+C)")
    return linhas


# ----------------------------------------------------------------------
# Arquivos
# ----------------------------------------------------------------------
def salvar_csv(caminho, cabecalho, linhas):
    with open(caminho, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cabecalho)
        w.writerows(linhas)


def ler_dados(caminho):
    linhas = []
    with open(caminho, newline="", encoding="utf-8") as f:
        for i, linha in enumerate(csv.reader(f)):
            if i == 0:
                continue
            linhas.append([float(v) for v in linha[:6]] + [int(float(linha[6]))])
    return linhas


# ----------------------------------------------------------------------
# Métricas de cada degrau
# ----------------------------------------------------------------------
def metricas_degraus(linhas, tolerancia_mm):
    """Para cada degrau: posição inicial, referência, sobressinal, tempo de subida
    (10-90 %), tempo de acomodação (entra e fica dentro de ±tolerância), erro
    final (média do último 1 s) e ângulo máximo."""
    resultado = []
    degraus = sorted({l[6] for l in linhas if l[6] > 0})
    for k in degraus:
        seg = [l for l in linhas if l[6] == k]
        if len(seg) < 10:
            continue
        t = [l[0] - seg[0][0] for l in seg]
        x = [l[2] for l in seg]
        ref = seg[-1][3]
        x0 = x[0]
        passo = ref - x0
        sinal = 1.0 if passo >= 0 else -1.0

        passou_mm = max(0.0, max((xi - ref) * sinal for xi in x))   # quanto passou da referência
        if abs(passo) > 1e-6:
            sobressinal = passou_mm / abs(passo) * 100.0
            frac = [(xi - x0) / passo for xi in x]
            t10 = next((ti for ti, f in zip(t, frac) if f >= 0.1), math.nan)
            t90 = next((ti for ti, f in zip(t, frac) if f >= 0.9), math.nan)
            subida = t90 - t10 if not (math.isnan(t10) or math.isnan(t90)) else math.nan
        else:
            sobressinal, subida = 0.0, math.nan

        fora = [ti for ti, xi in zip(t, x) if abs(xi - ref) > tolerancia_mm]
        if not fora:
            acomodacao = 0.0
        elif fora[-1] < t[-1] - 0.5:          # entrou e ficou pelo menos 0,5 s
            acomodacao = fora[-1]
        else:
            acomodacao = math.nan              # não acomodou dentro do degrau

        ultimo = [xi for ti, xi in zip(t, x) if ti >= t[-1] - 1.0]
        erro_final = sum(ultimo) / len(ultimo) - ref
        ang_max = max(abs(l[4]) for l in seg)

        resultado.append([k, round(x0, 1), round(ref, 1), round(passo, 1),
                          round(sobressinal, 1), round(subida, 2), round(acomodacao, 2),
                          round(erro_final, 1), round(ang_max, 2), round(passou_mm, 1)])
    return resultado


CAB_METRICAS = ["degrau", "posicao_inicial_mm", "referencia_mm", "passo_mm", "sobressinal_pct",
                "tempo_subida_10_90_s", "tempo_acomodacao_s", "erro_final_mm", "angulo_max_graus",
                "sobressinal_mm"]


def resumo(metricas, tolerancia_mm):
    def media(i):
        v = [m[i] for m in metricas if not math.isnan(m[i])]
        return sum(v) / len(v) if v else math.nan

    print("\n degrau | inicial -> ref (mm) | sobressinal       | subida | acomodacao | erro final | ang max")
    for m in metricas:
        print(f"  {m[0]:4d}  | {m[1]:7.1f} -> {m[2]:6.1f}  | {m[4]:6.1f} % {m[9]:5.1f} mm | {m[5]:5.2f} s | "
              f"{m[6]:7.2f} s  | {m[7]:+7.1f} mm | {m[8]:5.1f} gr")
    acomodou = sum(1 for m in metricas if not math.isnan(m[6]))
    print(f"\n Medias: sobressinal {media(4):.1f} % ({media(9):.1f} mm), subida {media(5):.2f} s, "
          f"acomodacao {media(6):.2f} s (tolerancia ±{tolerancia_mm:.0f} mm), "
          f"|erro final| {sum(abs(m[7]) for m in metricas) / max(len(metricas), 1):.1f} mm")
    print(f" Acomodou em {acomodou} de {len(metricas)} degraus")


# ----------------------------------------------------------------------
# Gráfico
# ----------------------------------------------------------------------
def grafico(linhas, caminho, tolerancia_mm, titulo):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("# matplotlib nao instalado: grafico nao gerado (pip install matplotlib)")
        return

    t = [l[0] for l in linhas]
    x = [l[2] for l in linhas]
    r = [l[3] for l in linhas]
    a = [l[4] for l in linhas]

    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True,
                           gridspec_kw={"height_ratios": [2.2, 1]})
    ax[0].plot(t, x, lw=1.2, label="posição da bola")
    ax[0].step(t, r, where="post", color="k", lw=1.0, label="referência")
    ax[0].fill_between(t, [ri - tolerancia_mm for ri in r], [ri + tolerancia_mm for ri in r],
                       step="post", color="0.5", alpha=0.15, label=f"±{tolerancia_mm:.0f} mm")
    ax[0].set_ylabel("posição [mm]")
    ax[0].grid(alpha=0.3)
    ax[0].legend(loc="upper right", fontsize=8)
    ax[0].set_title(titulo)

    ax[1].plot(t, a, lw=0.8, color="tab:orange")
    ax[1].set_ylabel("ângulo do servo [graus]")
    ax[1].set_xlabel("tempo [s]")
    ax[1].grid(alpha=0.3)

    # marca o início de cada degrau
    for i in range(1, len(linhas)):
        if linhas[i][6] != linhas[i - 1][6] and linhas[i][6] > 0:
            for eixo in ax:
                eixo.axvline(t[i], color="0.6", lw=0.6, ls="--")

    fig.tight_layout()
    fig.savefig(caminho, dpi=150)
    print(f"# grafico salvo em {caminho}")


# ----------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description="Registra o teste automatico de degraus da bola e viga.")
    p.add_argument("--porta", default="COM3", help="porta serial (padrao: COM3)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--nome", default=None, help="prefixo dos arquivos (padrao: teste_AAAAMMDD_HHMMSS)")
    p.add_argument("--nao-iniciar", action="store_true",
                   help="nao manda 't' (so grava; inicie o teste voce mesmo)")
    p.add_argument("--duracao-max", type=float, default=60.0,
                   help="tempo maximo de gravacao (s); estendido sozinho ate o fim do teste")
    p.add_argument("--tolerancia", type=float, default=10.0,
                   help="faixa de acomodacao em mm (padrao 10 = zona morta do firmware)")
    p.add_argument("--analisar", metavar="ARQUIVO_DADOS",
                   help="refaz metricas e grafico a partir de um <nome>_dados.csv ja gravado")
    args = p.parse_args()

    if args.analisar:
        linhas = ler_dados(args.analisar)
        nome = args.analisar[:-len("_dados.csv")] if args.analisar.endswith("_dados.csv") else args.analisar
    else:
        if not args.porta:
            p.error("informe --porta (ex.: --porta COM5) ou use --analisar")
        nome = args.nome or datetime.datetime.now().strftime("teste_%Y%m%d_%H%M%S")
        linhas = registrar(args.porta, args.baud, not args.nao_iniciar, args.duracao_max)
        if not linhas:
            sys.exit("Nenhum dado recebido. Confira a porta, o baud e se o firmware esta rodando.")
        salvar_csv(f"{nome}_dados.csv", COLUNAS, linhas)
        print(f"# {len(linhas)} amostras salvas em {nome}_dados.csv")

    metricas = metricas_degraus(linhas, args.tolerancia)
    if metricas:
        salvar_csv(f"{nome}_metricas.csv", CAB_METRICAS, metricas)
        print(f"# metricas salvas em {nome}_metricas.csv")
        resumo(metricas, args.tolerancia)
    else:
        print("# nenhum degrau encontrado nos dados (o teste foi iniciado?)")

    grafico(linhas, f"{nome}_grafico.png", args.tolerancia, f"Teste de degraus - {os.path.basename(nome)}")


if __name__ == "__main__":
    main()
