#!/usr/bin/env python3
"""
Ensaio de identificação da bola e viga: mede o atrito e monta a nova
função de transferência.

Usa o firmware ensaio_atrito/main.cpp. O script manda "e", grava o ensaio
inteiro (corridas com ângulo fixo + arranques) e depois:

  1) Corridas com ângulo fixo -> ajuste das POSIÇÕES medidas pela solução
     exata de  x'' = -Kg*sen(alfa) - b*x' - Fc*sinal(x') + c0
     (enquanto a bola rola num só sentido, x(t) tem forma fechada e fica
     linear em Kg, Fc e c0 para b e theta fixos; b e theta por varredura)
     Kg  = ganho real da planta (m/s² por rad de servo; modelo: 3,6308)
     b   = atrito viscoso (1/s)
     Fc  = atrito de rolamento (Coulomb) (m/s²)
     c0  -> desnível alfa0 = -c0/Kg
     e o atraso do atuador theta (servo + sensor), pelo início do movimento.
  2) Arranques -> atrito estático em cada posição da viga (e desnível local).
  3) Nova função de transferência:
        G(s) = X(s)/A(s) = -Kg e^(-theta s) / ( s (s + b) )
     e a G(z) com ZOH (T = 20 ms) + a equação a diferenças.
  4) Validação: simula o modelo identificado (com atrito) em cada corrida.

Instalação:  pip install pyserial numpy matplotlib
Uso:
    python registrar_atrito.py                       (porta COM3)
    python registrar_atrito.py --porta COM5 --nome atrito1
    python registrar_atrito.py --analisar atrito1_dados.csv
Feche o SerialPlot antes (a porta só abre em um programa).

Arquivos: <nome>_dados.csv, <nome>_eventos.csv, <nome>_modelo.txt,
          <nome>_corridas.png, <nome>_aceleracao.png, <nome>_arranque.png
"""
import argparse
import csv
import datetime
import math
import os
import re
import sys
import time

import numpy as np

T = 0.02                    # período de amostragem (s)
KB_MODELO = 3.6308          # ganho do modelo teórico (m/s² por rad)
COLUNAS = ["t_s", "t_ms", "posicao_mm", "referencia_mm", "angulo_graus", "velocidade_mm_s", "corrida"]

RE_INICIO = re.compile(r"#\s*INICIO\s+(\d+)\s+(CONST|RAMPA)\s+(.*)")
RE_ARRANQUE = re.compile(r"#\s*ARRANQUE\s+(\d+)\s+(.*)")
RE_FIM = re.compile(r"#\s*FIM\s+(\d+)\s+motivo=(\w+)(.*)")


def chave_valor(texto):
    return {k: float(v) for k, v in re.findall(r"(\w+)=([-+]?\d+(?:\.\d+)?)", texto)}


# ----------------------------------------------------------------------
# Aquisição
# ----------------------------------------------------------------------
def registrar(porta, baud, duracao_max):
    try:
        import serial
    except ImportError:
        sys.exit("Falta o pyserial: pip install pyserial")
    try:
        ser = serial.Serial(porta, baud, timeout=0.2)
    except serial.SerialException as erro:
        sys.exit(f"Nao consegui abrir {porta}: {erro}\nConfira a porta e feche o SerialPlot.")

    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.write(b"e\n")
    print(f"# enviado 'e' para {porta}: ensaio iniciado (Ctrl+C para parar)")

    linhas, eventos = [], []
    t0_ms, ultimo_ms, fim = None, 0.0, False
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
                eventos.append([ultimo_ms, texto])
                if "FIM DO ENSAIO" in texto or "ENSAIO ABORTADO" in texto:
                    fim = True
                    break
                continue
            partes = texto.split(",")
            if len(partes) < 6:
                continue
            try:
                t_ms, pos, ref, ang, vel, cor = (float(p) for p in partes[:6])
            except ValueError:
                continue
            if t0_ms is None:
                t0_ms = t_ms
            ultimo_ms = t_ms
            linhas.append([(t_ms - t0_ms) / 1000.0, t_ms, pos, ref, ang, vel, int(cor)])
    except KeyboardInterrupt:
        print("\n# interrompido (Ctrl+C): salvando o que foi gravado")
    finally:
        try:
            ser.write(b"q\n")
        except Exception:
            pass
        ser.close()
    if not fim:
        print("# aviso: o ensaio nao terminou")
    return linhas, eventos


def salvar_csv(caminho, cab, linhas):
    with open(caminho, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cab)
        w.writerows(linhas)


def ler(caminho_dados):
    linhas = []
    with open(caminho_dados, newline="", encoding="utf-8") as f:
        r = csv.reader(f)
        next(r)
        for l in r:
            linhas.append([float(v) for v in l[:6]] + [int(float(l[6]))])
    caminho_ev = caminho_dados.replace("_dados.csv", "_eventos.csv")
    eventos = []
    if os.path.exists(caminho_ev):
        with open(caminho_ev, newline="", encoding="utf-8") as f:
            r = csv.reader(f)
            next(r)
            eventos = [[float(l[0]), l[1]] for l in r]
    return linhas, eventos


# ----------------------------------------------------------------------
# Ferramentas numéricas
# ----------------------------------------------------------------------
def expm(M):
    """Exponencial de matriz (escalonamento e quadratura + Taylor)."""
    norma = np.linalg.norm(M, 1)
    s = max(0, int(np.ceil(np.log2(norma))) + 1) if norma > 0 else 0
    A = M / (2 ** s)
    E = np.eye(M.shape[0])
    termo = np.eye(M.shape[0])
    for k in range(1, 20):
        termo = termo @ A / k
        E = E + termo
    for _ in range(s):
        E = E @ E
    return E


def discretizar(Kg, b, Ts):
    """ZOH de G(s) = -Kg/(s(s+b)):  retorna num [n1, n0], den [1, d1, d0]."""
    A = np.array([[0.0, 1.0], [0.0, -b]])
    B = np.array([[0.0], [-Kg]])
    M = np.zeros((3, 3))
    M[:2, :2] = A
    M[:2, 2:] = B
    E = expm(M * Ts)
    Phi, Gam = E[:2, :2], E[:2, 2]
    den = np.array([1.0, -np.trace(Phi), np.linalg.det(Phi)])
    n1 = Gam[0]
    n0 = Phi[0, 1] * Gam[1] - Phi[1, 1] * Gam[0]
    return np.array([n1, n0]), den


# ----------------------------------------------------------------------
# Análise
# ----------------------------------------------------------------------
def separar(linhas, eventos):
    D = np.array([l[:6] for l in linhas])
    corrida = np.array([l[6] for l in linhas])
    info = {}
    for _, txt in eventos:
        m = RE_INICIO.search(txt)
        if m:
            k = int(m.group(1))
            info[k] = {"tipo": m.group(2), **chave_valor(m.group(3))}
            continue
        m = RE_ARRANQUE.search(txt)
        if m:
            info.setdefault(int(m.group(1)), {"tipo": "RAMPA"}).update(
                {"arranque_" + k: v for k, v in chave_valor(m.group(2)).items()})
            continue
        m = RE_FIM.search(txt)
        if m:
            info.setdefault(int(m.group(1)), {})["motivo"] = m.group(2)
    return D, corrida, info


def forma(t, b, theta):
    """Deslocamento por unidade de aceleração constante A, partindo do repouso
    após o atraso theta, com atrito viscoso b:  x - x0 = A * f(t)."""
    tau = np.clip(t - theta, 0.0, None)
    if b < 1e-6:
        return 0.5 * tau ** 2
    return tau / b - (1.0 - np.exp(-b * tau)) / b ** 2


def ajuste_global(corridas):
    """Ajusta Kg, Fc, c0 (lineares) e b, theta (varredura) às posições de todas
    as corridas que se moveram:  x_i(t) = x0_i + f(t; b, theta) * A_i,
    A_i = -Kg sen(alfa_i) - Fc s_i + c0  (s_i = sentido do movimento)."""
    melhor = None
    n = len(corridas)
    for b in np.arange(0.0, 2.01, 0.05):
        for theta in np.arange(0.0, 0.401, 0.01):
            linhas_X, ys = [], []
            for i, r in enumerate(corridas):
                f = forma(r["t"], b, theta)
                X = np.zeros((len(f), 3 + n))
                X[:, 0] = -f * math.sin(r["alfa"])
                X[:, 1] = -f * r["s"]
                X[:, 2] = f
                X[:, 3 + i] = 1.0                       # x0 de cada corrida
                linhas_X.append(X)
                ys.append(r["x"])
            X = np.vstack(linhas_X)
            y = np.concatenate(ys)
            c, *_ = np.linalg.lstsq(X, y, rcond=None)
            sse = float(np.sum((X @ c - y) ** 2))
            if melhor is None or sse < melhor[0]:
                melhor = (sse, b, theta, c, len(y))
    sse, b, theta, c, n_am = melhor
    Kg, Fc, c0 = c[:3]
    return dict(Kg=Kg, Fc=Fc, c0=c0, b=b, theta=theta, x0=c[3:], rms=math.sqrt(sse / n_am))


def analisar(linhas, eventos, nome):
    D, corrida, info = separar(linhas, eventos)
    t_all, x_all, ang_all = D[:, 0], D[:, 2] / 1000.0, D[:, 4]
    rel = []

    def p(txt=""):
        print(txt)
        rel.append(txt)

    # ---------------- corridas com ângulo fixo ----------------
    consts = sorted(k for k, v in info.items() if v.get("tipo") == "CONST")
    res_corridas = []
    for k in consts:
        m = corrida == k
        if m.sum() < 15:
            continue
        t = t_all[m] - t_all[m][0]
        x = x_all[m]
        desloc = x[-5:].mean() - x[:5].mean()
        res_corridas.append(dict(k=k, alfa=math.radians(info[k]["ang"]), t=t, x=x,
                                 s=float(np.sign(desloc)) if desloc != 0 else 0.0, desloc=desloc,
                                 motivo=info[k].get("motivo", "?"), x0=x[0], u0=info[k].get("u0", 0.0)))

    p("=" * 72)
    p(f"ENSAIO DE IDENTIFICACAO - {os.path.basename(nome)}")
    p("=" * 72)
    movidas = [r for r in res_corridas if abs(r["desloc"]) > 0.02 and r["motivo"] != "presa"]
    if len(movidas) < 3:
        p("Poucas corridas em que a bola andou (precisa de pelo menos 3). Aumente os angulos.")
        return
    g = ajuste_global(movidas)
    Kg, Fc, c0, b, theta = g["Kg"], g["Fc"], g["c0"], g["b"], g["theta"]
    alfa0 = -c0 / Kg

    p("\n1) CORRIDAS COM ANGULO FIXO")
    p(" corrida | angulo | partida | andou    | fim     | aceleracao inicial (modelo)")
    for r in res_corridas:
        A = -Kg * math.sin(r["alfa"]) - Fc * r["s"] + c0
        usada = "" if r in movidas else "   (nao usada no ajuste)"
        p(f"   {r['k']:3d}   | {math.degrees(r['alfa']):+5.1f}  | {r['x0']*1000:+6.1f} | {r['desloc']*1000:+6.1f} mm "
          f"| {r['motivo']:7s} | {A*1000:+7.1f} mm/s2{usada}")
        r["A"] = A
    p(f"\n   Ajuste das posicoes de {len(movidas)} corridas pela solucao exata de")
    p("   x'' = -Kg sen(alfa) - b x' - Fc sinal(x') + c0      (erro RMS do ajuste: "
      f"{g['rms']*1000:.1f} mm)")
    p(f"   Kg    = {Kg:.4f} m/s2/rad   (modelo teorico {KB_MODELO}; razao {Kg / KB_MODELO:.2f})")
    p(f"   b     = {b:.2f} 1/s          (atrito viscoso; resolucao da busca 0,05)")
    p(f"   Fc    = {Fc * 1000:.1f} mm/s2       (atrito de rolamento = {math.degrees(Fc / Kg):.2f} graus de servo)")
    p(f"   alfa0 = {math.degrees(alfa0):+.2f} graus        (desnivel)")
    p(f"   theta = {theta * 1000:.0f} ms          (atraso efetivo servo + sensor; resolucao 10 ms)")

    # ---------------- arranques ----------------
    por_pos = {}
    for k_, r in sorted(info.items()):
        if r.get("tipo") != "RAMPA":
            continue
        pos = round(r.get("arranque_pos", r.get("x0", 0.0)) / 10) * 10
        d = por_pos.setdefault(pos, {})
        direcao = int(r.get("arranque_dir", r.get("dir", 0)))
        if "arranque_ang" not in r:
            d.setdefault("nao_soltou", []).append(direcao)
            continue
        # instante em que a bola começou a se mexer (posição suavizada saiu 2 mm
        # da inicial); o ângulo que a soltou foi o comandado theta antes disso
        m = corrida == k_
        tt = t_all[m] - t_all[m][0]
        xs = np.convolve(x_all[m], np.ones(5) / 5, mode="same")
        ini = xs[2:min(len(xs), 25)].mean()
        mov = np.where(np.abs(xs[2:] - ini) > 0.002)[0]
        if len(mov):
            t_mov = tt[2 + mov[0]]
            angs = ang_all[m]
            i_sol = np.searchsorted(tt, t_mov - theta)
            d[direcao] = float(angs[max(0, min(i_sol, len(angs) - 1))])
        else:
            d[direcao] = r["arranque_ang"]
    p("\n2) ARRANQUE (angulo de servo que soltou a bola: inicio do movimento - atraso theta)")
    p("  posicao | sobe (+) | desce (-) | atrito estatico (meia faixa) | equilibrio local")
    tab_arr = []
    for pos in sorted(por_pos):
        d = por_pos[pos]
        if 1 in d and -1 in d:
            meia = (d[1] - d[-1]) / 2
            centro = (d[1] + d[-1]) / 2
            fs = Kg * math.sin(math.radians(meia))
            tab_arr.append((pos, d[1], d[-1], meia, centro))
            p(f"  {pos:+6.0f}  | {d[1]:+6.2f}   | {d[-1]:+6.2f}    | {meia:4.2f} graus = {fs * 1000:5.0f} mm/s2"
              f"        | {centro:+5.2f} graus")
        else:
            p(f"  {pos:+6.0f}  | incompleto (nao soltou no sentido {d.get('nao_soltou')})")
    if tab_arr:
        meias = np.array([t_[3] for t_ in tab_arr])
        Fs = Kg * math.sin(math.radians(float(np.median(meias))))
        p(f"  atrito estatico mediano: {np.median(meias):.2f} graus = {Fs * 1000:.0f} mm/s2"
          f" (inclui ate metade da folga do servo)")
        pior = tab_arr[int(np.argmax(meias))]
        p(f"  ponto que mais agarra: {pior[0]:+.0f} mm ({pior[3]:.2f} graus)")
    else:
        Fs = Fc

    # ---------------- nova função de transferência ----------------
    d_amostras = int(round(theta / T))
    num, den = discretizar(Kg, b, T)
    p("\n3) NOVA FUNCAO DE TRANSFERENCIA (linear, em torno do equilibrio)")
    if b > 1e-3:
        p(f"   G(s) = X(s)/A(s) = -{Kg:.4f} e^(-{theta:.3f} s) / ( s (s + {b:.3f}) )   [m/rad]")
    else:
        p(f"   G(s) = X(s)/A(s) = -{Kg:.4f} e^(-{theta:.3f} s) / s^2   [m/rad]")
    p(f"   (modelo anterior: G(s) = -{KB_MODELO} / s^2)")
    p(f"   ZOH, T = {T * 1000:.0f} ms, atraso = {d_amostras} amostra(s):")
    p(f"   G(z) = z^-{d_amostras} ({num[0]:.6e} z {num[1]:+.6e}) / (z^2 {den[1]:+.6f} z {den[2]:+.6f})")
    p(f"   polos em z = {np.round(np.roots(den), 6)}")
    p("   Equacao a diferencas (x em m, alfa em rad):")
    p(f"   x[k] = {-den[1]:+.6f} x[k-1] {-den[2]:+.6f} x[k-2]"
      f" {num[0]:+.6e} alfa[k-{1 + d_amostras}] {num[1]:+.6e} alfa[k-{2 + d_amostras}]")
    p("   Nao linearidades para simulacao:")
    p(f"   atrito de rolamento Fc = {Fc:.4f} m/s2, estatico Fs = {Fs:.4f} m/s2, desnivel {math.degrees(alfa0):+.2f} graus")

    # ---------------- validação ----------------
    p("\n4) VALIDACAO (modelo identificado com atrito, simulado em cada corrida)")
    for r in res_corridas:
        xs = simula(r["t"], r["x"][0], r["alfa"], math.radians(r["u0"]), Kg, b, Fc, Fs, c0, theta)
        r["x_modelo"] = xs
        rms = float(np.sqrt(np.mean((xs - r["x"]) ** 2))) * 1000
        nota = ""
        if abs(-Kg * math.sin(r["alfa"]) + c0) <= Fs and abs(r["desloc"]) > 0.02:
            nota = "  <- perto do limiar de arranque: o modelo nao solta a bola, a bancada soltou"
        p(f"   corrida {r['k']:2d} ({math.degrees(r['alfa']):+.0f} graus): erro RMS {rms:5.1f} mm{nota}")

    with open(f"{nome}_modelo.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(rel) + "\n")
    print(f"\n# relatorio salvo em {nome}_modelo.txt")
    theta_global[0] = theta
    graficos(nome, res_corridas, Kg, Fc, c0, tab_arr)


def simula(t, x0, alfa, alfa_antes, Kg, b, Fc, Fs, c0, theta, dt=0.001):
    """Modelo não linear identificado: x'' = -Kg sen(alfa(t-theta)) - b x' - Fc sinal(x') + c0."""
    x, v = x0, 0.0
    saida = []
    tk = 0.0
    for ti in t:
        while tk < ti:
            al = alfa if tk >= theta else alfa_antes
            motriz = -Kg * math.sin(al) + c0
            if abs(v) < 1e-4 and abs(motriz) <= Fs:
                v = 0.0
            else:
                sinal = math.copysign(1.0, v) if abs(v) >= 1e-4 else math.copysign(1.0, motriz)
                v += (motriz - b * v - Fc * sinal) * dt
                x += v * dt
            tk += dt
        saida.append(x)
    return np.array(saida)


theta_global = [0.0]


def graficos(nome, res, Kg, Fc, c0, tab_arr):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("# matplotlib nao instalado: sem graficos")
        return

    n = len(res)
    col = 4
    lin = int(math.ceil(n / col))
    fig, axs = plt.subplots(lin, col, figsize=(13, 3 * lin), squeeze=False)
    for ax, r in zip(axs.flat, res):
        ax.plot(r["t"], r["x"] * 1000, label="medido")
        ax.plot(r["t"], r["x_modelo"] * 1000, "--", label="modelo")
        ax.axvline(theta_global[0], color="0.6", lw=0.6, ls=":")
        ax.set_title(f"corrida {r['k']}: {math.degrees(r['alfa']):+.0f} graus", fontsize=9)
        ax.grid(alpha=0.3)
        ax.set_xlabel("t [s]", fontsize=8)
        ax.set_ylabel("x [mm]", fontsize=8)
    for ax in list(axs.flat)[n:]:
        ax.axis("off")
    axs.flat[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(f"{nome}_corridas.png", dpi=150)

    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    andou = [r for r in res if abs(r["desloc"]) > 0.02]
    parou = [r for r in res if abs(r["desloc"]) <= 0.02]
    ax.plot([math.degrees(r["alfa"]) for r in andou], [r["A"] * 1000 for r in andou], "o",
            label="aceleracao no inicio de cada corrida (ajuste)")
    if parou:
        ax.plot([math.degrees(r["alfa"]) for r in parou], [0.0] * len(parou), "kx", ms=9,
                label="nao saiu do lugar (atrito estatico)")
    g = np.linspace(-6, 6, 50)
    for s, rot in ((-1, "rolando para x < 0"), (1, "rolando para x > 0")):
        lado = g > 0 if s < 0 else g < 0
        ax.plot(g[lado], (-Kg * np.sin(np.radians(g[lado])) - Fc * s + c0) * 1000, "-", label=f"modelo ({rot})")
    ax.plot(g, -KB_MODELO * np.sin(np.radians(g)) * 1000, "k:", label="modelo teorico (sem atrito)")
    ax.set_xlabel("angulo do servo [graus]")
    ax.set_ylabel("aceleracao da bola [mm/s2]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(f"{nome}_aceleracao.png", dpi=150)

    if tab_arr:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        pos = [t_[0] for t_ in tab_arr]
        ax.plot(pos, [t_[1] for t_ in tab_arr], "^-", label="solta subindo o angulo")
        ax.plot(pos, [t_[2] for t_ in tab_arr], "v-", label="solta descendo o angulo")
        ax.plot(pos, [t_[4] for t_ in tab_arr], "k--", label="equilibrio local")
        ax.fill_between(pos, [t_[2] for t_ in tab_arr], [t_[1] for t_ in tab_arr], alpha=0.15,
                        label="faixa em que a bola fica parada")
        ax.set_xlabel("posicao na viga [mm]")
        ax.set_ylabel("angulo do servo [graus]")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(f"{nome}_arranque.png", dpi=150)
    print(f"# graficos salvos: {nome}_corridas.png, {nome}_aceleracao.png" + (f", {nome}_arranque.png" if tab_arr else ""))


# ----------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description="Ensaio de atrito e identificacao da bola e viga")
    p.add_argument("--porta", default="COM3")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--nome", default=None)
    p.add_argument("--duracao-max", type=float, default=1500.0, help="tempo maximo (s)")
    p.add_argument("--analisar", metavar="ARQUIVO_DADOS", help="refaz a analise de um <nome>_dados.csv")
    args = p.parse_args()

    if args.analisar:
        linhas, eventos = ler(args.analisar)
        nome = args.analisar[:-len("_dados.csv")] if args.analisar.endswith("_dados.csv") else args.analisar
    else:
        nome = args.nome or datetime.datetime.now().strftime("atrito_%Y%m%d_%H%M%S")
        linhas, eventos = registrar(args.porta, args.baud, args.duracao_max)
        if not linhas:
            sys.exit("Nenhum dado recebido. Confira a porta e o firmware (ensaio_atrito).")
        salvar_csv(f"{nome}_dados.csv", COLUNAS, linhas)
        salvar_csv(f"{nome}_eventos.csv", ["t_ms", "evento"], eventos)
        print(f"# {len(linhas)} amostras em {nome}_dados.csv, {len(eventos)} eventos em {nome}_eventos.csv")

    analisar(linhas, eventos, nome)


if __name__ == "__main__":
    main()
