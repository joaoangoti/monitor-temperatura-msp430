# Monitor de Temperatura para Vacinas e Insulina (MSP430F5529)

Sistema embarcado de baixo custo que monitora a temperatura de refrigeradores de vacinas e insulina em **dois canais simultâneos** (expansível até quatro), aciona **alarme sonoro e visual** quando a temperatura sai da faixa segura e mantém um **histórico com data e hora**, consultável pela porta serial.

![Montagem do protótipo](docs/montagemfisica.jpeg)

> Projeto final da disciplina **Laboratório de Sistemas Microprocessados (ENE0440)**, Universidade de Brasília, 2026/2.

---

## O problema

Vacinas e insulina precisam ficar entre **2 °C e 8 °C**. Fora dessa faixa, seja por falta de energia, porta aberta ou congelamento acidental, o medicamento pode perder eficácia.

Em unidades básicas de saúde, farmácias pequenas e na casa de pacientes, o controle costuma ser feito com termômetros simples e anotações em papel algumas vezes ao dia. Isso deixa duas lacunas:

- não há **alerta imediato** quando a temperatura sai da faixa;
- não há **histórico confiável** do que aconteceu durante a madrugada ou após uma queda de energia.

Os requisitos do projeto foram definidos a partir de entrevistas com um interno de medicina que atua numa UBS e com uma usuária de insulina.

## Funcionalidades

- Leitura de **2 sondas NTC** impermeáveis, com média digital a cada 2 s
- **Alarme com histerese temporal**: só dispara após 5 leituras seguidas fora da faixa (10 s), evitando falsos alarmes quando a porta é aberta brevemente
- Sinalização por **LED individual por canal**, LED geral e **buzzer** de 4096 Hz
- **Silenciamento** pelo botão S1 ou pelo comando `ACK`, mantendo os LEDs acesos até a temperatura normalizar
- **Relógio de tempo real** (DS1302) com bateria, que mantém data e hora mesmo sem energia
- **Histórico circular** de 32 registros por canal, com carimbo de data e hora
- **Interface serial** para consultar leituras, ajustar limites, acertar o relógio e extrair o histórico
- CPU em **modo de baixo consumo (LPM3)** na maior parte do tempo

## Arquitetura

![Arquitetura do sistema](docs/arquitetura.png)

## Uso dos recursos do MSP430F5529

O projeto integra oito periféricos do microcontrolador, programados por acesso direto aos registradores. A ideia central é que **o hardware trabalhe sozinho** e a CPU só acorde quando há algo a processar.

### UCS: sistema de clock
O cristal externo **XT1 de 32,768 kHz** alimenta o **ACLK**, que continua ativo em LPM3 e serve de base de tempo para os timers e a UART. O FLL referencia o DCO ao XT1, e MCLK/SMCLK rodam em cerca de 1,05 MHz nos breves momentos em que a CPU está acordada.

### Timer_A0: disparo da aquisição
Opera em modo UP com ACLK e **período de 250 ms** (`TA0CCR0 = 8191`). Em cada ciclo:
- **CCR2** gera uma interrupção antecipada que liga a alimentação dos divisores de tensão (pino P6.4), dando cerca de 15 ms para o capacitor de filtro estabilizar;
- **CCR1** (`OUTMOD_3`) gera uma borda que **dispara o ADC por hardware**, sem passar pela CPU.

### ADC12_A: conversão analógica
Converte em sequência os canais **A0 e A1** (12 bits, sample & hold de 64 ciclos). A referência é a própria alimentação (AVCC), e o divisor também é alimentado pelo mesmo barramento. A medição é **radiométrica**: variações da tensão de alimentação se cancelam.

### DMA: transferência sem CPU
A cada fim de conversão, o **canal 0 do DMA** copia o resultado de `ADC12MEMx` para um vetor na RAM. Ao fim de cada bloco, a rotina do DMA **desliga os divisores** (economia de energia) e acumula as amostras. Só depois de **8 sequências (2 s)** ela acorda a CPU para processar a média.

![Fluxo de aquisição](docs/fluxo-aquisicao.png)

### Timer_A2: PWM do buzzer
Gera um sinal **PWM de 4096 Hz** (32768 / 8, duty de 50%) no pino P2.4, próximo da frequência de ressonância do buzzer piezoelétrico AT3040 (4000 ± 300 Hz).

### GPIO e interrupções
- Saídas para os LEDs de alarme de cada canal (P4.0 e P4.1), o LED geral (P1.0) e um LED de heartbeat (P4.7)
- O botão **S1** (P2.1, pull-up interno, borda de descida) gera uma interrupção que silencia o buzzer
- Comunicação com o **DS1302** por bit-bang de 3 fios (P3.0 a P3.2)

### USCI_A1: UART
Interface serial a **9600 bps (8N1)**, pelo backchannel USB da LaunchPad, operando direto sobre o ACLK (`UCA1BR0 = 3`, `UCBRS = 3`). A interrupção de recepção acorda a CPU ao chegar um fim de linha, e o comando é interpretado.

### LPM3: baixo consumo
Com aquisição, transferência e temporização feitas por hardware, a CPU passa a maior parte do tempo em **LPM3**, acordando apenas a cada 2 s, ao receber um comando serial ou quando o botão é pressionado.

## Lógica do alarme

![Máquina de estados do alarme](docs/estados-alarme.png)

## Medição de temperatura

Cada canal é um divisor de tensão: resistor de precisão de **43 kΩ** em série com o **NTC de 10 kΩ** (β = 3950), com um capacitor de **100 nF** em paralelo como filtro passa-baixas.

A temperatura é obtida pela equação β:

```
R_NTC = 43000 · ADC / (4095 − ADC)
1/T = 1/T₀ + (1/β) · ln(R_NTC / R₀)      (T₀ = 298,15 K, R₀ = 10 kΩ)
```

| Parâmetro | Valor |
|---|---|
| Sensibilidade na faixa de 2 °C a 8 °C | ≈ 49 LSB/°C (≈ 0,02 °C/LSB) |
| Constante de tempo do filtro (a 2 °C) | ≈ 1,8 ms (f_c ≈ 90 Hz) |
| Potência média dissipada no NTC (divisor chaveado) | ≤ 9,5 µW |
| Corrente nos LEDs | ≈ 3,9 mA |

Os valores são armazenados em **décimos de grau** (`int16_t`), evitando ponto flutuante.

## Comandos seriais

| Comando | Função |
|---|---|
| `STATUS` | Temperatura, limites e estado dos dois canais |
| `GET n` | Leitura do canal n |
| `LIM n min max` | Ajusta os limites do canal n (°C) |
| `LOG n k` | Últimos k registros do canal n |
| `TIME` | Data, hora e tempo de operação |
| `SETTIME aa mm dd hh mm ss` | Acerta o relógio |
| `ACK` | Silencia o alarme remotamente |

Exemplo:
```
> STATUS
CH1: 9.7 C lim 2.0..8.0 [ALARME]
CH2: 5.3 C lim 2.0..8.0 [OK]
> ACK
OK
> LOG 1 3
CH1 2026-11-30 15:04:00 T=5.0 [OK]
CH1 2026-11-30 15:03:00 T=5.0 [OK]
CH1 2026-11-30 15:02:20 T=9.7 [ALARME]
```

## Hardware

Lista de materiais e mapeamento de pinos: [`hardware/componentes.md`](hardware/componentes.md).
Custo total dos componentes: **R$ 264,31**.

## Como compilar e gravar

1. Abra o projeto no **Code Composer Studio**.
2. Conecte a **MSP-EXP430F5529LP** via USB.
3. Compile e grave (*Debug* ou *Flash*).
4. Abra um terminal serial na porta da LaunchPad (*Application/User UART*) a **9600 bps, 8N1**.
5. Acerte o relógio com `SETTIME` e consulte com `STATUS`.

## Limitações e próximos passos

- O histórico fica na **RAM** e é perdido em caso de reset ou falta de energia. A bateria mantém apenas o relógio.
- A validação foi feita por **simulação numérica** (erro máximo estimado de 0,3 °C) e por análise do firmware. Os ensaios completos em bancada ainda estão pendentes.
- Próximos passos: calibração das sondas, ajuste do tempo de estabilização do ADC, medição do consumo real e gravação do histórico em memória não volátil.

> Este protótipo é um projeto acadêmico e **não é um instrumento clínico validado**.

## Autores

- **João Pedro de Oliveira Angoti**
- **Vitor Gabriel Carvalho Souza**

Professor: Eduardo B. R. F. Paiva, Departamento de Engenharia Elétrica, UnB.
