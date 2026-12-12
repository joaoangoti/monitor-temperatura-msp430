/*
 * Monitor de temperatura multicanal (vacinas / insulina) - MSP430F5529 LaunchPad
 * Projeto Final de Sistemas Microprocessados.
 *
 * Fluxo:
 *   TimerA0 (ACLK) --borda TA0.1--> ADC12 (sequencia A0..A(N_CH-1)) --DMA--> adc_buf[]
 *   DMA conclui o bloco -> ISR acumula N_AVG sequencias -> acorda a CPU (main)
 *   main converte para graus C, avalia limites/alarmes, grava log (com data/hora
 *   do RTC DS1302) e atende a UART. CPU dorme em LPM3 o resto do tempo.
 *
 * Numero de canais: mude so N_CH (1 a 4). Pinos, ADC, LEDs e DMA se ajustam.
 *
 * MAPA DE PINOS:
 *   P6.0..P6.(N_CH-1)  A0..  entradas dos divisores com NTC (canais 1..N_CH)
 *   P6.4        GPIO    habilita os divisores (so liga durante a amostragem)
 *   P4.4 / P4.5 UCA1    UART (backchannel USB da LaunchPad), 9600 8N1
 *   P4.0..P4.(N_CH-1)   LEDs de alarme dos canais
 *   P4.7        GPIO    LED verde da placa (batimento: pisca a cada atualizacao)
 *   P1.0        GPIO    LED vermelho da placa (alarme geral)
 *   P2.4        TA2.1   buzzer passivo (PWM ~4 kHz)
 *   P2.1        GPIO    botao S1 da placa (reconhece/silencia alarme)
 *   P3.0        GPIO    DS1302 DAT (I/O)       \
 *   P3.1        GPIO    DS1302 CLK (SCLK)       > protocolo de 3 fios por bit-bang
 *   P3.2        GPIO    DS1302 RST (CE)        /
 *   P5.4 / P5.5 XT1     cristal 32768 Hz da placa
 *
 * Comandos UART (terminar com Enter):
 *   STATUS | GET n | LIM n min max | LOG n k | TIME | SETTIME aa mm dd hh mm ss | ACK | DBG
 *   ex.: SETTIME 26 11 28 14 30 00
 */

#include <msp430.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ---------------------------- Configuracao ---------------------------- */
#define N_CH            2          /* 1 a 4 */
#if (N_CH < 1) || (N_CH > 4)
#error "N_CH deve ficar entre 1 e 4 (A0..A3 em P6.0..P6.3; P6.4 e o enable)"
#endif
#define CH_MASK         ((1u << N_CH) - 1u)

#define USAR_DMA        1          /* 1 = DMA (padrao); 0 = ADC12 por interrupcao, so p/ diagnostico */

#define ACLK_HZ         32768UL

#define SAMPLE_MS       250                                  /* periodo entre sequencias do ADC */
#define SAMPLE_TICKS    (ACLK_HZ * SAMPLE_MS / 1000UL)       /* 8192 (< 65536) */
#define N_AVG           8                                    /* sequencias promediadas por atualizacao */
#define UPDATE_S        ((N_AVG * SAMPLE_MS) / 1000)         /* atualizacao a cada 2 s */

#define SETTLE_MS       40                                   /* divisor + 100 nF: pior caso (-30 C) pede ~34 ms p/ erro < 0,5 LSB */
#define SETTLE_TICKS    (ACLK_HZ * SETTLE_MS / 1000UL)

/* NTC em beta (ajuste com os dados da sonda; anuncio: 10k +-1%, B3950) */
#define R_FIXO          43000.0f   /* resistor fixo (P6.4 -> A_n); NTC fica entre A_n e GND */
#define R0_NTC          10000.0f   /* resistencia do NTC a 25 C */
#define BETA            3950.0f
#define T0_K            298.15f
#define ADC_MIN_VALIDO  50         /* abaixo/acima disso: sensor em curto/aberto */
#define ADC_MAX_VALIDO  4045
#define TEMP_INVALIDA   INT16_MIN

/* Limites padrao em decimos de grau C (2.0 a 8.0 C = refrigerador de vacinas) */
#define LIM_MIN_PADRAO  170
#define LIM_MAX_PADRAO  270

#define ALARME_CONFIRMA 5          /* atualizacoes seguidas fora da faixa p/ disparar (evita porta aberta) */
#define LOG_EVERY_N     30         /* grava no log a cada N atualizacoes (30 x 2 s = 1 min) */
#define LOG_LEN         32
#define RX_MAX          40

#define DIV_EN_ON()     (P6OUT |= BIT4)
#define DIV_EN_OFF()    (P6OUT &= ~BIT4)
#define LED_VIVO        BIT7       /* P4.7 */
#define LED_ALARME      BIT0       /* P1.0 */

/* DS1302 (bit-bang na porta 3) */
#define DS_DAT          BIT0       /* P3.0 */
#define DS_CLK          BIT1       /* P3.1 */
#define DS_RST          BIT2       /* P3.2 */
#define DS_DELAY()      __delay_cycles(5)   /* ~5 us com MCLK ~1,05 MHz (DS1302 pede >= 1 us a 2 V) */

#define DS_REG_SEC      0
#define DS_REG_MIN      1
#define DS_REG_HOUR     2
#define DS_REG_DATE     3
#define DS_REG_MONTH    4
#define DS_REG_DAY      5
#define DS_REG_YEAR     6
#define DS_REG_WP       7          /* protecao de escrita: 0x80 = protegido, 0x00 = livre */
#define DS_CMD(reg, rd) (0x80 | ((reg) << 1) | (rd))   /* bit6 = 0 -> registradores do relogio */

/* ------------------------------- Tipos -------------------------------- */
enum { EST_OK = 0, EST_ALARME, EST_SILENCIADO };

typedef struct {
    int16_t temp_dC;      /* ultima temperatura (decimos de C) */
    int16_t lim_min_dC;
    int16_t lim_max_dC;
    uint8_t fora_cnt;     /* atualizacoes consecutivas fora da faixa */
    uint8_t estado;       /* EST_* */
} canal_t;

typedef struct {
    uint8_t ano, mes, dia, hora, min, seg;   /* ano = 0..99 (20aa) */
} hora_t;

typedef struct {
    uint32_t t_s;         /* segundos desde o boot */
    hora_t   h;           /* data/hora do RTC; so vale se h_ok */
    int16_t  temp_dC;
    uint8_t  estado;
    uint8_t  h_ok;
} amostra_t;

/* ------------------------------ Estado -------------------------------- */
static canal_t   canal[N_CH];
static amostra_t logbuf[N_CH][LOG_LEN];
static uint8_t   log_head[N_CH], log_cnt[N_CH], log_div;
static uint32_t  uptime_s;
static uint8_t   buzzer_ligado;
static volatile uint16_t dbg_ta0, dbg_seq;      /* contadores p/ o comando DBG */

/* compartilhados com ISRs */
static volatile uint16_t adc_buf[N_CH];        /* DMA escreve aqui */
static uint32_t          acc[N_CH];            /* so a ISR do DMA usa */
static uint8_t           n_acc;
static volatile uint32_t soma_pronta[N_CH];
static volatile uint8_t  nova_media, cmd_pronto, btn_ack;
static volatile char     rx_buf[RX_MAX];
static volatile uint8_t  rx_len;

/* ------------------------------ UART ---------------------------------- */
static void uart_putc(char c)
{
    while (!(UCA1IFG & UCTXIFG));
    UCA1TXBUF = c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_print_u32(uint32_t v)
{
    char b[11];
    uint8_t i = 0;
    do { b[i++] = '0' + (v % 10); v /= 10; } while (v);
    while (i) uart_putc(b[--i]);
}

static void uart_print_2d(uint8_t v)           /* 0..99 com dois digitos */
{
    uart_putc('0' + (v / 10));
    uart_putc('0' + (v % 10));
}

static void uart_print_dC(int16_t v)           /* decimos de C -> "-18.4" */
{
    if (v == TEMP_INVALIDA) { uart_puts("--.-"); return; }
    if (v < 0) { uart_putc('-'); v = -v; }
    uart_print_u32(v / 10);
    uart_putc('.');
    uart_putc('0' + (v % 10));
}

static void uart_print_hora(const hora_t *h)   /* "2026-11-28 14:30:15" */
{
    uart_puts("20"); uart_print_2d(h->ano); uart_putc('-');
    uart_print_2d(h->mes); uart_putc('-');
    uart_print_2d(h->dia); uart_putc(' ');
    uart_print_2d(h->hora); uart_putc(':');
    uart_print_2d(h->min); uart_putc(':');
    uart_print_2d(h->seg);
}

static void uart_init(void)
{
    P4SEL |= BIT4 | BIT5;                      /* UCA1 TXD/RXD (backchannel) */
    UCA1CTL1 |= UCSWRST;
    UCA1CTL1 |= UCSSEL__ACLK;                  /* ACLK: continua valido em LPM3 */
    UCA1BR0 = 3; UCA1BR1 = 0;                  /* 32768 Hz -> 9600 baud */
    UCA1MCTL = UCBRS_3 | UCBRF_0;
    UCA1CTL1 &= ~UCSWRST;
    UCA1IE |= UCRXIE;
}

/* ----------------------------- Clock (UCS) ---------------------------- */
static void clock_init(void)
{
    P5SEL |= BIT4 | BIT5;                      /* XT1 */
    UCSCTL6 &= ~XT1OFF;
    UCSCTL6 |= XCAP_3;
    do {
        UCSCTL7 &= ~(XT2OFFG | XT1LFOFFG | DCOFFG);
        SFRIFG1 &= ~OFIFG;
        __delay_cycles(100000);
    } while (SFRIFG1 & OFIFG);
    /* ACLK = XT1 (32768 Hz), MCLK/SMCLK = DCO ~1,05 MHz (FLL referenciado ao XT1) */
}

/* ------------------------------ GPIO ---------------------------------- */
static void gpio_init(void)
{
    P4DIR |= CH_MASK | LED_VIVO;
    P4OUT &= ~(CH_MASK | LED_VIVO);
    P1DIR |= LED_ALARME;
    P1OUT &= ~LED_ALARME;
    P6DIR |= BIT4;                             /* habilita divisores */
    DIV_EN_OFF();
    P6SEL |= CH_MASK;                          /* A0..A(N_CH-1) */

    P2DIR &= ~BIT1;                            /* S1 com pull-up, borda de descida */
    P2REN |= BIT1;
    P2OUT |= BIT1;
    P2IES |= BIT1;
    P2IFG &= ~BIT1;
    P2IE  |= BIT1;                             /* TODO: debounce */
}

/* ---------------------- Timer + ADC12 + DMA --------------------------- */
static void adc_dma_timer_init(void)
{
    volatile uint8_t *mctl = (volatile uint8_t *)&ADC12MCTL0;
    uint8_t i;

    /* ADC12: sequencia A0..A(N_CH-1), disparada por TA0.1, VR+ = AVCC (ratiometrico) */
    ADC12CTL0 = ADC12SHT0_4 | ADC12MSC | ADC12ON;       /* 64 ciclos de S&H, resolucao 12 bits */
    ADC12CTL1 = ADC12SHS_1 | ADC12SHP | ADC12CONSEQ_1;  /* trigger TA0.1, sequencia unica (rearmada na ISR) */
    for (i = 0; i < N_CH; i++) mctl[i] = i;              /* ADC12INCH = i, ref = AVCC/AVSS */
    mctl[N_CH - 1] |= ADC12EOS;                          /* fim da sequencia */

#if USAR_DMA
    /* DMA0: o fim da sequencia dispara a copia de MEM0..MEM(N_CH-1) -> adc_buf[] */
    DMACTL0 = DMA0TSEL__ADC12IFG;
    __data16_write_addr((unsigned short)&DMA0SA, (unsigned long)&ADC12MEM0);
    __data16_write_addr((unsigned short)&DMA0DA, (unsigned long)&adc_buf[0]);
    DMA0SZ  = N_CH;
    DMA0CTL = DMADT_5 | DMADSTINCR_3 | DMASRCINCR_3 | DMAIE;   /* bloco repetido: em modo sequencia o ADC12
                                                               * so dispara o DMA no fim da sequencia (EOS),
                                                               * entao um disparo tem que copiar o bloco todo */
    DMA0CTL |= DMAEN;
#else
    ADC12IE = (uint16_t)(1u << (N_CH - 1));    /* diagnostico: interrupcao no fim da sequencia, sem DMA */
#endif

    ADC12CTL0 |= ADC12ENC;

    /* TimerA0: periodo SAMPLE_MS. CCR1 (set/reset) gera a borda que dispara o ADC;
     * CCR2 interrompe SETTLE_MS antes para ligar os divisores. */
    TA0CCR0  = SAMPLE_TICKS - 1;
    TA0CCR1  = SAMPLE_TICKS / 2;
    TA0CCTL1 = OUTMOD_3;
    TA0CCR2  = (SAMPLE_TICKS / 2) - SETTLE_TICKS;
    TA0CCTL2 = CCIE;
    TA0CTL   = TASSEL__ACLK | MC__UP | TACLR;
}

/* ---------------------------- Buzzer (PWM) ---------------------------- */
static void buzzer(uint8_t on)
{
    if (on == buzzer_ligado) return;
    buzzer_ligado = on;
    if (on) {
        P2DIR |= BIT4;
        P2SEL |= BIT4;                         /* TA2.1 */
        TA2CCR0  = 7;                          /* 32768/8 = 4096 Hz (ressonancia do piezo), ok em LPM3 */
        TA2CCR1  = 4;
        TA2CCTL1 = OUTMOD_7;
        TA2CTL   = TASSEL__ACLK | MC__UP | TACLR;
    } else {
        TA2CTL = MC__STOP | TACLR;
        P2SEL &= ~BIT4;
        P2OUT &= ~BIT4;
    }
}

/* ------------------- RTC DS1302 (3 fios, bit-bang) -------------------- */
/* Nunca escreve no registrador 0x90 (trickle charge): fica desligado, seguro p/ CR2032 */
static void ds_init(void)
{
    P3DIR |= DS_DAT | DS_CLK | DS_RST;
    P3OUT &= ~(DS_DAT | DS_CLK | DS_RST);
}

static void ds_write_byte(uint8_t b)           /* LSB primeiro, dado muda com CLK em 0 */
{
    uint8_t i;
    P3DIR |= DS_DAT;
    for (i = 0; i < 8; i++) {
        if (b & 1) P3OUT |= DS_DAT; else P3OUT &= ~DS_DAT;
        DS_DELAY();
        P3OUT |= DS_CLK;  DS_DELAY();
        P3OUT &= ~DS_CLK; DS_DELAY();
        b >>= 1;
    }
}

static void ds_write_reg(uint8_t reg, uint8_t val)
{
    P3OUT &= ~DS_CLK;
    P3OUT |= DS_RST;  DS_DELAY();
    ds_write_byte(DS_CMD(reg, 0));
    ds_write_byte(val);
    P3OUT &= ~DS_RST; DS_DELAY();
}

static uint8_t ds_read_reg(uint8_t reg)
{
    uint8_t cmd = DS_CMD(reg, 1), v = 0, i;

    P3OUT &= ~DS_CLK;
    P3OUT |= DS_RST;  DS_DELAY();
    P3DIR |= DS_DAT;
    for (i = 0; i < 8; i++) {                  /* envia o comando de leitura */
        if (cmd & 1) P3OUT |= DS_DAT; else P3OUT &= ~DS_DAT;
        cmd >>= 1;
        DS_DELAY();
        P3OUT |= DS_CLK;  DS_DELAY();
        if (i == 7) P3DIR &= ~DS_DAT;          /* libera a linha antes da ultima borda de descida */
        P3OUT &= ~DS_CLK; DS_DELAY();
    }
    for (i = 0; i < 8; i++) {                  /* o DS1302 coloca cada bit na borda de descida */
        if (P3IN & DS_DAT) v |= (uint8_t)(1u << i);
        if (i < 7) {
            P3OUT |= DS_CLK;  DS_DELAY();
            P3OUT &= ~DS_CLK; DS_DELAY();
        }
    }
    P3OUT &= ~DS_RST;
    P3DIR |= DS_DAT;
    P3OUT &= ~DS_DAT;
    DS_DELAY();
    return v;
}

static uint8_t bcd2bin(uint8_t b) { return (uint8_t)((b >> 4) * 10 + (b & 0x0F)); }
static uint8_t bin2bcd(uint8_t b) { return (uint8_t)(((b / 10) << 4) | (b % 10)); }

/* Retorna 1 se leu uma data/hora valida; 0 se parado, desconectado ou nao configurado */
static uint8_t rtc_ler(hora_t *h)
{
    uint8_t s, s2, m, hr, d, mo, y, tent;

    for (tent = 0; tent < 2; tent++) {
        s  = ds_read_reg(DS_REG_SEC);
        m  = ds_read_reg(DS_REG_MIN);
        hr = ds_read_reg(DS_REG_HOUR);
        d  = ds_read_reg(DS_REG_DATE);
        mo = ds_read_reg(DS_REG_MONTH);
        y  = ds_read_reg(DS_REG_YEAR);
        s2 = ds_read_reg(DS_REG_SEC);
        if (s2 >= s) break;                    /* se virou o minuto no meio da leitura, le de novo */
    }

    if (s & 0x80) return 0;                    /* CH = 1: oscilador parado */
    if (hr & 0x80) return 0;                   /* modo 12 h: nao usamos */

    h->seg  = bcd2bin(s & 0x7F);
    h->min  = bcd2bin(m & 0x7F);
    h->hora = bcd2bin(hr & 0x3F);
    h->dia  = bcd2bin(d & 0x3F);
    h->mes  = bcd2bin(mo & 0x1F);
    h->ano  = bcd2bin(y);

    if (h->seg > 59 || h->min > 59 || h->hora > 23) return 0;
    if (h->dia < 1 || h->dia > 31 || h->mes < 1 || h->mes > 12 || h->ano > 99) return 0;
    return 1;
}

static void rtc_ajustar(const hora_t *h)
{
    ds_write_reg(DS_REG_WP, 0x00);             /* libera escrita */
    ds_write_reg(DS_REG_MIN,   bin2bcd(h->min));
    ds_write_reg(DS_REG_HOUR,  bin2bcd(h->hora));   /* bit7 = 0: modo 24 h */
    ds_write_reg(DS_REG_DATE,  bin2bcd(h->dia));
    ds_write_reg(DS_REG_MONTH, bin2bcd(h->mes));
    ds_write_reg(DS_REG_DAY,   1);             /* dia da semana: nao usado */
    ds_write_reg(DS_REG_YEAR,  bin2bcd(h->ano));
    ds_write_reg(DS_REG_SEC,   bin2bcd(h->seg));    /* CH = 0: liga o oscilador (por ultimo) */
    ds_write_reg(DS_REG_WP, 0x80);             /* protege de novo */
}

/* ------------------------ Conversao e alarmes ------------------------- */
static int16_t adc_para_dC(float raw)
{
    float r, inv_t, t_c;
    if (raw < ADC_MIN_VALIDO || raw > ADC_MAX_VALIDO) return TEMP_INVALIDA;
    r = R_FIXO * raw / (4095.0f - raw);                  /* NTC embaixo do divisor */
    inv_t = (1.0f / T0_K) + logf(r / R0_NTC) / BETA;     /* equacao beta */
    t_c = (1.0f / inv_t) - 273.15f;
    return (int16_t)(t_c * 10.0f + (t_c >= 0 ? 0.5f : -0.5f));
}

static void log_amostra(uint8_t i)
{
    amostra_t *a = &logbuf[i][log_head[i]];
    a->t_s = uptime_s;
    a->h_ok = rtc_ler(&a->h);
    a->temp_dC = canal[i].temp_dC;
    a->estado = canal[i].estado;
    log_head[i] = (log_head[i] + 1) % LOG_LEN;
    if (log_cnt[i] < LOG_LEN) log_cnt[i]++;
    /* TODO (opcional): persistir na flash do MSP ou numa EEPROM externa */
}

static void avalia_canal(uint8_t i)
{
    canal_t *c = &canal[i];
    uint8_t fora = (c->temp_dC == TEMP_INVALIDA) ||
                   (c->temp_dC < c->lim_min_dC) || (c->temp_dC > c->lim_max_dC);
    if (fora) {
        if (c->fora_cnt < 255) c->fora_cnt++;
        if (c->fora_cnt >= ALARME_CONFIRMA && c->estado == EST_OK) {
            c->estado = EST_ALARME;
            log_amostra(i);                              /* registra o inicio do evento */
        }
    } else {
        c->fora_cnt = 0;
        c->estado = EST_OK;                              /* volta sozinho ao normal */
    }
}

static void atualiza_saidas(void)
{
    uint8_t i, leds = 0, alarme = 0, buz = 0;
    for (i = 0; i < N_CH; i++) {
        if (canal[i].estado != EST_OK)     { leds |= (uint8_t)(1u << i); alarme = 1; }
        if (canal[i].estado == EST_ALARME) buz = 1;
    }
    P4OUT = (P4OUT & ~CH_MASK) | leds;
    if (alarme) P1OUT |= LED_ALARME; else P1OUT &= ~LED_ALARME;
    buzzer(buz);
}

static void ack_alarmes(void)
{
    uint8_t i;
    for (i = 0; i < N_CH; i++)
        if (canal[i].estado == EST_ALARME) canal[i].estado = EST_SILENCIADO;
    atualiza_saidas();
}

static void processa_medias(void)
{
    uint32_t soma[N_CH];
    uint8_t i;

    __disable_interrupt();
    for (i = 0; i < N_CH; i++) soma[i] = soma_pronta[i];
    nova_media = 0;
    __enable_interrupt();

    uptime_s += UPDATE_S;
    P4OUT ^= LED_VIVO;

    for (i = 0; i < N_CH; i++) {
        canal[i].temp_dC = adc_para_dC((float)soma[i] / N_AVG);
        avalia_canal(i);
    }
    if (++log_div >= LOG_EVERY_N) {
        log_div = 0;
        for (i = 0; i < N_CH; i++) log_amostra(i);
    }
    atualiza_saidas();
}

/* ---------------------------- Comandos UART --------------------------- */
static const char *const EST_TXT[] = { "OK", "ALARME", "SILENCIADO" };

static char *prox_int(char *p, int *out)       /* le um inteiro; NULL se nao achar */
{
    char *fim;
    long v = strtol(p, &fim, 10);
    if (fim == p) return NULL;
    *out = (int)v;
    return fim;
}

static void imprime_canal(uint8_t i)
{
    uart_puts("CH"); uart_print_u32(i + 1); uart_puts(": ");
    uart_print_dC(canal[i].temp_dC);
    uart_puts(" C  lim ");
    uart_print_dC(canal[i].lim_min_dC); uart_puts("..");
    uart_print_dC(canal[i].lim_max_dC);
    uart_puts("  [");
    uart_puts(EST_TXT[canal[i].estado]);
    uart_puts("]\r\n");
}

static void cmd_log(uint8_t i, uint8_t k)
{
    uint8_t j, idx;
    if (k > log_cnt[i]) k = log_cnt[i];
    for (j = 0; j < k; j++) {                            /* mais recente primeiro */
        idx = (log_head[i] + LOG_LEN - 1 - j) % LOG_LEN;
        uart_puts("CH"); uart_print_u32(i + 1); uart_putc(' ');
        if (logbuf[i][idx].h_ok) {
            uart_print_hora(&logbuf[i][idx].h);
        } else {
            uart_puts("t="); uart_print_u32(logbuf[i][idx].t_s); uart_putc('s');
        }
        uart_puts(" T="); uart_print_dC(logbuf[i][idx].temp_dC);
        uart_puts(" ["); uart_puts(EST_TXT[logbuf[i][idx].estado]); uart_puts("]\r\n");
    }
}

static void cmd_time(void)
{
    hora_t h;
    if (rtc_ler(&h)) {
        uart_print_hora(&h);
    } else {
        uart_puts("RTC nao configurado/desconectado (use SETTIME aa mm dd hh mm ss)");
    }
    uart_puts("  uptime="); uart_print_u32(uptime_s); uart_puts("s\r\n");
}

static void cmd_dbg(void)                                /* diagnostico da cadeia timer->ADC->DMA */
{
    uart_puts("ta0=");    uart_print_u32(dbg_ta0);
    uart_puts(" seq=");   uart_print_u32(dbg_seq);
    uart_puts(" ifg=");   uart_print_u32(ADC12IFG);
    uart_puts(" buf0=");  uart_print_u32(adc_buf[0]);
    uart_puts(" buf1=");  uart_print_u32(adc_buf[N_CH > 1 ? 1 : 0]);
#if USAR_DMA
    uart_puts(" dma0sz="); uart_print_u32(DMA0SZ);
    uart_puts(" dmaifg="); uart_print_u32((DMA0CTL & DMAIFG) ? 1 : 0);
#endif
    uart_puts(" (ta0/seq devem subir ~4 por segundo)\r\n");
}

static void cmd_settime(char *args)                      /* SETTIME aa mm dd hh mm ss */
{
    int v[6];
    uint8_t k;
    hora_t h;
    char *p = args;

    for (k = 0; k < 6 && p; k++) p = prox_int(p, &v[k]);
    if (!p) { uart_puts("ERRO: SETTIME aa mm dd hh mm ss\r\n"); return; }

    if (v[0] >= 2000) v[0] -= 2000;                      /* aceita 2026 ou 26 */
    if (v[0] < 0 || v[0] > 99 || v[1] < 1 || v[1] > 12 || v[2] < 1 || v[2] > 31 ||
        v[3] < 0 || v[3] > 23 || v[4] < 0 || v[4] > 59 || v[5] < 0 || v[5] > 59) {
        uart_puts("ERRO: valor fora da faixa\r\n");
        return;
    }
    h.ano = (uint8_t)v[0]; h.mes = (uint8_t)v[1]; h.dia = (uint8_t)v[2];
    h.hora = (uint8_t)v[3]; h.min = (uint8_t)v[4]; h.seg = (uint8_t)v[5];
    rtc_ajustar(&h);
    cmd_time();                                          /* confirma lendo de volta */
}

static void processa_comando(void)
{
    char buf[RX_MAX];
    char *p;
    int n, mn, mx;
    uint8_t i;

    __disable_interrupt();
    strcpy(buf, (const char *)rx_buf);
    rx_len = 0;
    cmd_pronto = 0;
    __enable_interrupt();

    for (i = 0; buf[i]; i++)
        if (buf[i] >= 'a' && buf[i] <= 'z') buf[i] -= 32;

    if (!strncmp(buf, "STATUS", 6)) {
        for (i = 0; i < N_CH; i++) imprime_canal(i);
    } else if (!strncmp(buf, "GET", 3)) {
        if (prox_int(buf + 3, &n) && n >= 1 && n <= N_CH) imprime_canal(n - 1);
        else uart_puts("ERRO: GET n\r\n");
    } else if (!strncmp(buf, "LIM", 3)) {
        p = prox_int(buf + 3, &n);
        if (p) p = prox_int(p, &mn);
        if (p) p = prox_int(p, &mx);
        if (p && n >= 1 && n <= N_CH && mn < mx) {       /* inteiros em C; ex.: LIM 2 -25 -15 */
            canal[n - 1].lim_min_dC = mn * 10;
            canal[n - 1].lim_max_dC = mx * 10;
            imprime_canal(n - 1);
        } else uart_puts("ERRO: LIM n min max\r\n");
    } else if (!strncmp(buf, "LOG", 3)) {
        p = prox_int(buf + 3, &n);
        if (p) p = prox_int(p, &mn);
        if (p && n >= 1 && n <= N_CH && mn > 0) cmd_log(n - 1, (uint8_t)mn);
        else uart_puts("ERRO: LOG n k\r\n");
    } else if (!strncmp(buf, "DBG", 3)) {
        cmd_dbg();
    } else if (!strncmp(buf, "SETTIME", 7)) {
        cmd_settime(buf + 7);
    } else if (!strncmp(buf, "TIME", 4)) {
        cmd_time();
    } else if (!strncmp(buf, "ACK", 3)) {
        ack_alarmes();
        uart_puts("OK\r\n");
    } else {
        uart_puts("Comandos: STATUS | GET n | LIM n min max | LOG n k | TIME | SETTIME aa mm dd hh mm ss | ACK | DBG\r\n");
    }
}

/* -------------------------------- main -------------------------------- */
int main(void)
{
    uint8_t i;
    hora_t h;

    WDTCTL = WDTPW | WDTHOLD;                  /* TODO: considerar watchdog em producao */

    for (i = 0; i < N_CH; i++) {
        canal[i].temp_dC = TEMP_INVALIDA;
        canal[i].lim_min_dC = LIM_MIN_PADRAO;
        canal[i].lim_max_dC = LIM_MAX_PADRAO;
        canal[i].fora_cnt = 0;
        canal[i].estado = EST_OK;
    }

    clock_init();
    gpio_init();
    ds_init();
    uart_init();
    adc_dma_timer_init();
    __enable_interrupt();

    uart_puts("\r\nMonitor de temperatura pronto. Digite um comando.\r\n");
    uart_puts(rtc_ler(&h) ? "RTC: ok\r\n"
                          : "RTC: nao configurado (use SETTIME aa mm dd hh mm ss)\r\n");

    while (1) {
        __disable_interrupt();                 /* evita perder evento entre o teste e o sono */
        if (!nova_media && !cmd_pronto && !btn_ack)
            __bis_SR_register(LPM3_bits | GIE);
        __enable_interrupt();

        if (nova_media) processa_medias();
        if (cmd_pronto) processa_comando();
        if (btn_ack)    { btn_ack = 0; ack_alarmes(); }
    }
}

/* -------------------------------- ISRs -------------------------------- */
#pragma vector = TIMER0_A1_VECTOR
__interrupt void TA0_CCR2_ISR(void)
{
    switch (__even_in_range(TA0IV, 14)) {
    case 4:  DIV_EN_ON(); dbg_ta0++; break;    /* CCR2: liga os divisores antes da amostragem */
    default: break;
    }
}

/* Acumula uma sequencia completa de N_CH amostras; retorna 1 quando a media esta pronta */
static uint8_t acumula_sequencia(void)
{
    uint8_t i;
    DIV_EN_OFF();
    /* Com disparo por timer em CONSEQ_1, o ADC12ENC precisa ser desligado e
     * religado entre sequencias; senao as proximas bordas do TA0.1 sao ignoradas. */
    ADC12CTL0 &= ~ADC12ENC;
    ADC12CTL0 |=  ADC12ENC;
    dbg_seq++;
    for (i = 0; i < N_CH; i++) acc[i] += adc_buf[i];
    if (++n_acc >= N_AVG) {
        for (i = 0; i < N_CH; i++) { soma_pronta[i] = acc[i]; acc[i] = 0; }
        n_acc = 0;
        nova_media = 1;
        return 1;
    }
    return 0;
}

#if USAR_DMA
#pragma vector = DMA_VECTOR
__interrupt void DMA_ISR(void)
{
    switch (__even_in_range(DMAIV, 16)) {
    case 2:                                    /* DMA0 concluiu o bloco de N_CH amostras */
        if (acumula_sequencia()) __bic_SR_register_on_exit(LPM3_bits);
        break;
    default: break;
    }
}
#else
#pragma vector = ADC12_VECTOR
__interrupt void ADC12_ISR(void)
{
    volatile uint16_t *mem = (volatile uint16_t *)&ADC12MEM0;
    uint8_t i;
    switch (__even_in_range(ADC12IV, 34)) {
    case (6 + 2 * (N_CH - 1)):                 /* fim da sequencia (ADC12IFG do ultimo canal) */
        for (i = 0; i < N_CH; i++) adc_buf[i] = mem[i];
        if (acumula_sequencia()) __bic_SR_register_on_exit(LPM3_bits);
        break;
    default: break;
    }
}
#endif

#pragma vector = USCI_A1_VECTOR
__interrupt void USCI_A1_ISR(void)
{
    char c;
    switch (__even_in_range(UCA1IV, 4)) {
    case 2:                                    /* RX */
        c = UCA1RXBUF;
        if (c == '\r' || c == '\n') {
            if (rx_len > 0 && !cmd_pronto) {
                rx_buf[rx_len] = '\0';
                cmd_pronto = 1;
                __bic_SR_register_on_exit(LPM3_bits);
            }
        } else if (rx_len < RX_MAX - 1 && !cmd_pronto) {
            rx_buf[rx_len++] = c;
        }
        break;
    default: break;
    }
}

#pragma vector = PORT2_VECTOR
__interrupt void PORT2_ISR(void)
{
    switch (__even_in_range(P2IV, 16)) {
    case 4:                                    /* P2.1 (S1) */
        btn_ack = 1;
        __bic_SR_register_on_exit(LPM3_bits);
        break;
    default: break;
    }
}
