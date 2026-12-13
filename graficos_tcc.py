"""Recebe um ensaio da ESP32 ou abre um CSV salvo e gera gráficos com zoom da partida."""
import argparse
import csv
import math
from pathlib import Path
from queue import Empty, Queue
import sys
from threading import Event, Thread

COLUNAS_ANTERIORES = ("t_us", "alvo_rpm", "rpm_a", "rpm_b", "pwm_a", "pwm_b", "estado")
COLUNAS = (*COLUNAS_ANTERIORES[:-1], "pwm_pi_a", "pwm_pi_b", "estado")


def receber_ensaio(porta):
    import serial

    comandos = Queue()
    pedir_novamente = Event()

    def ler_teclado():
        try:
            for linha in sys.stdin:
                comando = linha.strip().lower()
                if comando == "d":
                    pedir_novamente.clear()
                comandos.put(comando)
                if comando == "d":
                    pedir_novamente.wait()
        finally:
            comandos.put(None)

    with serial.Serial(baudrate=115200, timeout=0.1, write_timeout=0.5) as conexao:
        conexao.port = porta
        conexao.dtr = False
        conexao.rts = False
        conexao.open()
        print("1/2 inicia | 0 para | +/- ajusta RPM | t coordenação | r libera falha")
        print("Depois da parada, envie d para salvar. Use Enter após cada comando.")
        Thread(target=ler_teclado, daemon=True).start()
        total = None
        linhas_csv = []
        pendente = b""
        try:
            while True:
                try:
                    comando = comandos.get_nowait()
                except Empty:
                    comando = ""
                if comando is None:
                    raise ValueError("Terminal fechado antes de receber o ensaio.")
                if comando:
                    if total is not None:
                        print("Aguarde a exportação do ensaio.")
                    elif comando in {"1", "2", "0", "+", "-", "t", "r", "h", "d"}:
                        conexao.write(comando.encode("ascii"))
                    else:
                        print("Envie um comando por vez.")
                dados = pendente + conexao.read(conexao.in_waiting or 1)
                *linhas, pendente = dados.split(b"\n")
                for linha in linhas:
                    texto = linha.decode("utf-8", errors="replace").strip()
                    if texto.startswith("TCC_CSV_INICIO,"):
                        total = int(texto.split(",", 1)[1])
                        linhas_csv = []
                        print(f"Recebendo {total} amostras...")
                    elif texto.startswith("TCC_CSV_FIM,") and total is not None:
                        if int(texto.split(",", 1)[1]) != total or len(linhas_csv) != total + 1:
                            print("Exportação incompleta. Envie 'd' novamente na mesma conexão.")
                            total = None
                            linhas_csv = []
                            pedir_novamente.set()
                        else:
                            return linhas_csv
                    elif total is not None:
                        linhas_csv.append(texto)
                    elif texto:
                        print(texto)
                        if texto.startswith(("Pare com '0'", "Nenhum ensaio no buffer.")):
                            pedir_novamente.set()
        except (KeyboardInterrupt, ValueError):
            conexao.write(b"0")
            raise


def ler_amostras(linhas):
    leitor = csv.DictReader(linhas)
    cabecalho = tuple(leitor.fieldnames or ())
    if cabecalho not in (COLUNAS, COLUNAS_ANTERIORES):
        raise ValueError("Use um CSV exportado pelo firmware v1.6.0 ou posterior.")
    resultado = []
    tempo_anterior = -1
    for linha in leitor:
        if None in linha or any(v is None for v in linha.values()):
            raise ValueError(f"Amostra incompleta na linha {leitor.line_num}.")
        tempo = int(linha["t_us"])
        rotacao = tuple(float(linha[c]) for c in ("alvo_rpm", "rpm_a", "rpm_b"))
        pwm = (int(linha["pwm_a"]), int(linha["pwm_b"]))
        pwm_pi = tuple(int(linha[c]) if linha.get(c) else None
                       for c in ("pwm_pi_a", "pwm_pi_b"))
        estado = linha["estado"]
        if (tempo < tempo_anterior or any(not math.isfinite(v) or v < 0 for v in rotacao)
                or any(not 0 <= v <= 255 for v in (*pwm, *pwm_pi) if v is not None)
                or not estado):
            raise ValueError(f"Amostra inválida na linha {leitor.line_num}.")
        resultado.append((tempo, *rotacao, *pwm, *pwm_pi, estado))
        tempo_anterior = tempo
    if len(resultado) < 2 or resultado[0][0] != 0:
        raise ValueError("O CSV precisa conter ao menos duas amostras e começar em t_us = 0.")
    return resultado


def gerar_graficos(amostras, vbus, saida, titulo):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    tempos, alvo, rpm_a, rpm_b, pwm_a, pwm_b, pi_a, pi_b, _ = zip(*amostras)
    segundos = [v / 1_000_000 for v in tempos]
    volts_a = [vbus * pwm / 255 for pwm in pwm_a]
    volts_b = [vbus * pwm / 255 for pwm in pwm_b]
    erro_a = [r - y for r, y in zip(alvo, rpm_a)]
    erro_b = [r - y for r, y in zip(alvo, rpm_b)]

    with plt.rc_context({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}):
        figura, eixos = plt.subplots(2, 2, figsize=(11, 6.8), sharex=True)
        paineis = (
            ("Tensão média estimada", "Tensão (V)", volts_a, volts_b, True),
            ("PWM aplicado", "PWM (0 a 255)", pwm_a, pwm_b, True),
            ("Rotação filtrada", "Rotação (RPM)", rpm_a, rpm_b, False),
            ("Erro de velocidade", "Alvo − rotação (RPM)", erro_a, erro_b, False),
        )
        for eixo, (nome, unidade, serie_a, serie_b, degraus) in zip(eixos.flat, paineis):
            estilo = "steps-post" if degraus else "default"
            eixo.plot(segundos, serie_a, label="Roda A", color="#17658a", linewidth=1.7,
                      drawstyle=estilo)
            eixo.plot(segundos, serie_b, label="Roda B", color="#af510a", linewidth=1.5,
                      linestyle="--", drawstyle=estilo)
            eixo.set_title(nome, loc="left", fontweight="bold", pad=9)
            eixo.set_ylabel(unidade)
            eixo.grid(alpha=0.23, linewidth=0.65)
            eixo.margins(x=0.012)
        eixos[0, 0].set_ylim(0, vbus * 1.05)
        eixos[0, 1].set_ylim(0, 265)
        eixos[1, 0].step(segundos, alvo, where="post", color="#535860", linewidth=1.2,
                         linestyle=":", label="Referência")
        eixos[1, 1].axhline(0, color="#535860", linewidth=0.8)
        eixos[1, 0].legend(loc="best", frameon=False)
        for eixo in eixos[1]:
            eixo.set_xlabel("Tempo desde o início (s)")

        figura.suptitle(titulo, x=0.10, y=0.98, ha="left", fontsize=18, fontweight="bold")
        figura.text(0.10, 0.927, f"Vbarramento = {vbus:g} V  ·  Tensão estimada = Vbarramento × PWM / 255",
                    color="#535860")
        figura.tight_layout(rect=(0.04, 0.035, 0.98, 0.89), h_pad=2.2, w_pad=2.5)
        figura.savefig(saida / "graficos.png", dpi=220)
        figura.savefig(saida / "graficos.pdf")
        plt.close(figura)

        zoom, (eixo_pwm, eixo_rpm) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        for rotulo, cor, estilo, pwm, pi, rpm in (
            ("A", "#17658a", "-", pwm_a, pi_a, rpm_a),
            ("B", "#af510a", "--", pwm_b, pi_b, rpm_b),
        ):
            if any(v is not None for v in pi):
                eixo_pwm.step(segundos, pi, where="post", color=cor, linestyle=":",
                              linewidth=1.8, alpha=0.68, label=f"PI calculado {rotulo}")
            eixo_pwm.step(segundos, pwm, where="post", color=cor, linestyle=estilo,
                          linewidth=2, label=f"Aplicado {rotulo}")
            eixo_rpm.plot(segundos, rpm, color=cor, linestyle=estilo,
                          linewidth=1.8, label=f"Roda {rotulo}")

        eixo_rpm.step(segundos, alvo, where="post", color="#535860", linestyle=":",
                      label="Referência")
        eixo_pwm.set(xlim=(0, min(2.0, max(0.01, segundos[-1]))),
                     ylim=(0, 265), ylabel="PWM (0 a 255)")
        eixo_rpm.set(xlabel="Tempo desde o início (s)", ylabel="Rotação (RPM)")
        eixo_pwm.set_title("PWM calculado pelo PI e PWM aplicado", loc="left", fontweight="bold")
        if all(v is None for v in (*pi_a, *pi_b)):
            eixo_pwm.set_title("PWM aplicado", loc="left", fontweight="bold")
        for eixo in (eixo_pwm, eixo_rpm):
            eixo.grid(alpha=0.23, linewidth=0.65)
            eixo.legend(loc="best", ncol=2, frameon=False)
        zoom.suptitle(f"{titulo} | Partida", x=0.095, ha="left", fontweight="bold")
        zoom.tight_layout(rect=(0.03, 0.02, 0.98, 0.94))
        zoom.savefig(saida / "rampa_partida.png", dpi=220)
        zoom.savefig(saida / "rampa_partida.pdf")
        plt.close(zoom)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    origem = parser.add_mutually_exclusive_group(required=True)
    origem.add_argument("--porta", help="Porta serial, por exemplo COM5")
    origem.add_argument("--entrada", type=Path, help="CSV de um ensaio já salvo")
    parser.add_argument("--vbus", type=float, default=24.0,
                        help="Tensão do barramento em volts (padrão: %(default)g V)")
    parser.add_argument("--saida", type=Path, default=Path("resultado"), help="Pasta dos resultados")
    parser.add_argument("--titulo", default="Ensaio de controle coordenado", help="Título da figura")
    args = parser.parse_args()
    if not math.isfinite(args.vbus) or args.vbus <= 0:
        parser.error("--vbus deve ser um número positivo em volts.")
    try:
        if args.porta:
            linhas = receber_ensaio(args.porta)
        else:
            linhas = args.entrada.read_text(encoding="utf-8-sig").splitlines()
        amostras = ler_amostras(linhas)
        args.saida.mkdir(parents=True, exist_ok=True)
        destino_csv = args.saida / "ensaio.csv"
        with destino_csv.open("w", encoding="utf-8", newline="") as arquivo:
            escritor = csv.writer(arquivo)
            escritor.writerow(COLUNAS)
            escritor.writerows(amostras)
        # O CSV já está preservado caso haja falha na geração das figuras.
        gerar_graficos(amostras, args.vbus, args.saida, args.titulo)
    except KeyboardInterrupt:
        print("\nCaptura cancelada.", file=sys.stderr)
        return 130
    except (OSError, ValueError, TypeError, ImportError) as exc:
        print(f"Erro: {exc}", file=sys.stderr)
        return 1
    print(f"{len(amostras)} amostras em {args.saida.resolve()}")
    print(f"Estado final registrado: {amostras[-1][-1]}")
    print("Arquivos: ensaio.csv, graficos.png/.pdf e rampa_partida.png/.pdf.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
