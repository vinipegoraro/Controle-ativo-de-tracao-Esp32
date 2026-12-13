TCC v1.6.4 — Ganhos do PI e gráficos com barramento padrão de 24 V

Roda A: Kp = 0,41371, Ki = 0,27461, PWM base = 100.
Roda B: Kp = 0,413710, Ki = 0,27461, PWM base = 100.

Abra no VS Code a pasta que contém platformio.ini. Compile e grave na ESP32
com PlatformIO: Build e PlatformIO: Upload. O código inteiro está em src/main.cpp.
Ao ligar ou reiniciar a placa, o framework Arduino chama setup().
O monitor serial indica TCC v1.6.4. Os motores começam com PWM zero.

No Terminal do VS Code, a partir da pasta do projeto, instale as dependências:
  py -m pip install -r requirements.txt

Feche o Serial Monitor. Use a mesma porta COM exibida no log do Upload.
Para listar as portas disponíveis:
  py -m serial.tools.list_ports -v

Exemplo para COM5 com barramento de 24 V:
  py graficos_tcc.py --porta COM5 --saida ensaio_A

Troque COM5 pela porta da sua ESP32. O script usa 24 V por padrão.
Para informar outro valor medido, passe --vbus com o valor em volts.
Use ponto para decimais.
Nesse terminal, digite um comando por vez e pressione Enter.
+/- altera a referência. 1/2 inicia. 0 encerra antes dos 20 s.
Com o ensaio encerrado, digite d. O script recebe o CSV e gera ensaio.csv,
graficos.png/.pdf e rampa_partida.png/.pdf.

O buffer fica em RAM, guarda o último ensaio e é substituído ao iniciar outro.
Mantenha a mesma conexão do início até o d: reiniciar a ESP32 apaga os dados.
O ensaio dura até 20 s. O PI e o buffer atualizam a cada 10 ms nominais
(100 Hz). Após os primeiros ciclos, a rotação é estimada em uma janela
móvel de aproximadamente 50 ms com as cinco últimas contagens.
O CSV inclui tempo em microssegundos, referência, RPM filtrado, PWM aplicado,
PWM calculado pelo PI e estado. Os campos pwm_pi_a e pwm_pi_b ficam em branco
quando o PI daquela roda está suspenso ou durante a parada. A última amostra
registra PWM zero e o último RPM disponível.

O arquivo rampa_partida mostra os primeiros 2 s, com o PWM calculado pelo PI
em pontilhado e o PWM aplicado a cada roda após o limitador de variação.
No modo normal, passos inteiros de 2 ou 3 unidades por ciclo limitam
a variação do PWM a 240 unidades por segundo em média no período nominal.

A tensão do gráfico é uma estimativa em magnitude (Vbarramento × PWM / 255),
com barramento assumido constante. Para medir tensão real nos motores é
necessária instrumentação adequada para a saída PWM da ponte H.
O erro de cada roda é referência menos RPM filtrado. A referência consta
no gráfico de rotação. A leitura do RPM usa a calibração existente.

Para repetir os gráficos a partir de um CSV salvo:
  py graficos_tcc.py --entrada ensaio_A/ensaio.csv --saida revisao_A

O arquivo exemplo_simulado.png mostra os quatro gráficos com dados simulados.
