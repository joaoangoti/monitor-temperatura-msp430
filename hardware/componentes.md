# Componentes e Conexões

## Lista de materiais

| Componente | Especificação | Qtd. | Função no projeto | Custo (R$) |
|---|---|:-:|---|--:|
| MSP430F5529 LaunchPad | Texas Instruments MSP-EXP430F5529LP | 1 | Microcontrolador principal | 170,00 |
| Sonda de temperatura NTC | Termistor 10 kΩ ±1%, β = 3950, cabo impermeável de 2 m | 2 (+1 reserva) | Sensor de temperatura de cada canal | 24,87 |
| Resistor de precisão | 43 kΩ ±1%, filme metálico, 1/4 W | 2 | Divisor de tensão com o NTC | 1,26 |
| Capacitor cerâmico | 100 nF / 50 V (código 104) | 2 | Filtro passa-baixas na entrada do ADC | 1,50 |
| Módulo RTC DS1302 | Relógio de tempo real, interface de 3 fios, suporte para CR2032 | 1 | Data e hora dos registros | 6,90 |
| Bateria CR2032 | Lítio 3 V | 1 | Mantém o relógio durante falta de energia | 2,63 |
| Buzzer passivo piezoelétrico | AT3040, ressonância 4000 ± 300 Hz | 1 | Alarme sonoro (PWM de 4096 Hz) | 18,04 |
| LED vermelho 5 mm | Difuso | 2 | Indicador de alarme por canal | 1,18 |
| Resistor | 360 Ω ±5%, 1/4 W | 2 | Limitador de corrente dos LEDs (~3,9 mA) | 0,68 |
| Protoboard e jumpers | 400/830 pontos, jumpers M-M e M-F | 1 kit | Montagem do protótipo | 37,25 |
| **Total** | | | | **264,31** |

> Recursos da própria LaunchPad também utilizados: botão S1 (silenciar alarme), LED vermelho P1.0 (alarme geral), LED verde P4.7 (heartbeat) e cristal XT1 de 32,768 kHz.

## Mapeamento de pinos

| Pino | Periférico | Conexão |
|---|---|---|
| P6.0 (A0) | ADC12_A | Divisor do canal 1 (43 kΩ + NTC + 100 nF) |
| P6.1 (A1) | ADC12_A | Divisor do canal 2 (43 kΩ + NTC + 100 nF) |
| P6.4 | GPIO saída | Alimentação chaveada dos divisores (ligada só durante a leitura) |
| P4.0 / P4.1 | GPIO saída | LEDs de alarme dos canais 1 e 2 (via 360 Ω) |
| P1.0 / P4.7 | GPIO (onboard) | LED de alarme geral / LED de heartbeat |
| P2.4 (TA2.1) | Timer_A2 PWM | Buzzer piezoelétrico |
| P2.1 | GPIO + interrupção | Botão S1 (silenciar alarme) |
| P3.0 / P3.1 / P3.2 | GPIO bit-bang | DS1302: DAT / CLK / RST |
| P4.4 / P4.5 | USCI_A1 UART | Serial via USB, 9600 bps 8N1 |
| P5.4 / P5.5 | UCS | Cristal XT1 32,768 kHz |
| 3V3 / GND | Alimentação | VCC do DS1302 e terra comum |

## Esquemático elétrico

![Esquemático elétrico](esquematico-eletrico.png)

## Montagem no protoboard

![Montagem no Fritzing](montagem-fritzing.png)
