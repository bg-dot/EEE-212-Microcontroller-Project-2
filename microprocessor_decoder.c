#include <MKL25Z4.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#define BUZZER_PIN      0   
#define MIC_PIN_ADC     9   
#define TRIG_PIN        1   
#define ECHO_PIN        2   
#define BUTTON_PIN      3   
#define TSI_CH_MAIN     10  
#define TSI_THRESHOLD   50
#define PASSWORD        "1234"

#define LCD_RS_PIN      2
#define LCD_RW_PIN      4
#define LCD_EN_PIN      5

#define UART_BDL_VAL    68

#define PI 3.14159265f
/* 8 kHz puts Nyquist at 4 kHz: the highest hopped tone is 1200 + 233*10 = 3530 Hz.
   (At 4 kHz, every tone above 2 kHz aliased onto a different bin.) */
#define SAMPLING_RATE   8000
#define GOERTZEL_THRESHOLD  16000.0f
#define MIC_DC_OFFSET   39000
#define MAX_MSG_LEN     4

const int fib_seq[] = {1, 2, 3, 5, 8, 13, 21, 34, 55, 89, 144, 233};
#define FIB_LEN 12

#define BIT_TONE_MS   100
#define BIT_GAP_MS    50
#define BIT_SLOT_MS   150
#define CHAR_GAP_MS   200   /* extra silence the encoder leaves after every character */
#define SYNC_GAP_MS   500   /* silence between the sync tone and the first bit */
#define SYNC_SAMPLES  200   /* 25 ms windows while looking for the sync tone */
#define BIT_PRE_MS    15    /* listen to the middle of the 100 ms tone: [15 ms, 85 ms] */
#define BIT_SAMPLES   560   /* 70 ms at 8 kHz */
#define GOERTZEL_MS   ((BIT_SAMPLES * 1000) / SAMPLING_RATE)
#define BIT_RATIO     1.4f
#define BIT_MIN_MAG   1400.0f /* was 1000 for 390 samples; magnitude scales with N */

volatile char secret_message[MAX_MSG_LEN + 1]; 
volatile char rx_buffer[32];
volatile int rx_index = 0;
volatile int password_received = 0;

int tsi_baseline = 0;

/* Short, uncalibrated busy wait. Only used where a minimum delay is enough
   (LCD strobes, ultrasonic trigger) and by Measure_Distance, whose 0.055
   factor was calibrated against this loop. */
void delay_us(uint32_t us) { for (volatile uint32_t i = 0; i < us * 4; i++); }

/* Everything whose timing matters (tones, sampling, bit slots) runs on
   SysTick, polled, so it is derived from the real core clock. */
static void SysTick_Start(uint32_t ticks) {
    SysTick->CTRL = 0;
    SysTick->LOAD = ticks - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}
static void SysTick_WaitTick(void) { while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)); }
static void SysTick_Stop(void) { SysTick->CTRL = 0; }

void delay_ms(uint32_t ms) {
    SysTick_Start(SystemCoreClock / 1000);
    while (ms--) SysTick_WaitTick();
    SysTick_Stop();
}


void IntToString(int n, char *buffer) {
    int i = 0;
    if (n == 0) { buffer[i++] = '0'; buffer[i] = '\0'; return; }
    int temp_n = n;
    while (temp_n > 0) { buffer[i++] = (temp_n % 10) + '0'; temp_n /= 10; }
    buffer[i] = '\0';
    for (int j = 0; j < i / 2; j++) {
        char temp = buffer[j]; buffer[j] = buffer[i - j - 1]; buffer[i - j - 1] = temp;
    }
}

void UART1_Init(void) {
    SIM->SCGC4 |= SIM_SCGC4_UART1_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
    PORTE->PCR[0] = PORT_PCR_MUX(3);
    PORTE->PCR[1] = PORT_PCR_MUX(3);
    UART1->BDH = 0; UART1->BDL = UART_BDL_VAL;
    UART1->C2 = UART_C2_TE_MASK | UART_C2_RE_MASK | UART_C2_RIE_MASK;
    NVIC_EnableIRQ(UART1_IRQn);
}

void UART_SendStr(char *str) {
    while(*str) {
        while(!(UART1->S1 & UART_S1_TDRE_MASK));
        UART1->D = *str++;
    }
}

void UART1_IRQHandler(void) {
    if (UART1->S1 & UART_S1_RDRF_MASK) {
        char c = UART1->D;
        

        while(!(UART1->S1 & UART_S1_TDRE_MASK)); UART1->D = c; 

        if (c == '#' || c == '\r') {
            rx_buffer[rx_index] = '\0';
            password_received = 1;
            rx_index = 0;
            while(!(UART1->S1 & UART_S1_TDRE_MASK)); UART1->D = '\r';
            while(!(UART1->S1 & UART_S1_TDRE_MASK)); UART1->D = '\n';
        } else if (c != '\n') {
            if (rx_index < 30) rx_buffer[rx_index++] = c;
            else rx_index = 0;
        }
    }
}

void LCD_Pulse(void) { PTA->PSOR = (1 << LCD_EN_PIN); delay_us(10); PTA->PCOR = (1 << LCD_EN_PIN); delay_us(10); }
void LCD_Cmd(uint8_t cmd) { PTA->PCOR = (1 << LCD_RS_PIN) | (1 << LCD_RW_PIN); PTD->PDOR = cmd; LCD_Pulse(); delay_ms(2); }
void LCD_Data(uint8_t data) { PTA->PSOR = (1 << LCD_RS_PIN); PTA->PCOR = (1 << LCD_RW_PIN); PTD->PDOR = data; LCD_Pulse(); delay_us(50); }
void LCD_Init(void) {
    SIM->SCGC5 |= SIM_SCGC5_PORTD_MASK | SIM_SCGC5_PORTA_MASK;
    for(int i=0; i<8; i++) PORTD->PCR[i] = PORT_PCR_MUX(1);
    PTD->PDDR = 0xFF;
    PORTA->PCR[LCD_RS_PIN]=PORT_PCR_MUX(1); PORTA->PCR[LCD_RW_PIN]=PORT_PCR_MUX(1); PORTA->PCR[LCD_EN_PIN]=PORT_PCR_MUX(1);
    PTA->PDDR |= (1<<LCD_RS_PIN) | (1<<LCD_RW_PIN) | (1<<LCD_EN_PIN);
    delay_ms(50); LCD_Cmd(0x38); LCD_Cmd(0x0C); LCD_Cmd(0x01); delay_ms(2);
}
void LCD_Print(char *str) { while(*str) LCD_Data(*str++); }
void LCD_Clear(void) { LCD_Cmd(0x01); delay_ms(2); }
void LCD_SetCursor(uint8_t row, uint8_t col) { LCD_Cmd((row == 0 ? 0x80 : 0xC0) + col); }

void ADC_Init(void) {
    SIM->SCGC6 |= SIM_SCGC6_ADC0_MASK; SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
    PORTB->PCR[1] = 0;
    ADC0->CFG1 = ADC_CFG1_ADICLK(0) | ADC_CFG1_MODE(3) | ADC_CFG1_ADIV(1);
    ADC0->CFG2 = ADC_CFG2_ADLSTS(3); ADC0->SC2 = 0; ADC0->SC3 = 0;
}
int ADC_Read(void) {
    ADC0->SC1[0] = ADC_SC1_ADCH(MIC_PIN_ADC);
    while(!(ADC0->SC1[0] & ADC_SC1_COCO_MASK));
    return (int)ADC0->R[0];
}

void Play_Tone(int freq_hz, int duration_ms) {
    if (freq_hz < 50) freq_hz = 50;
    /* One SysTick period per half cycle: the tone lands on the exact frequency
       the decoder listens for, whatever the core clock is. */
    uint32_t half_periods = (uint32_t)(2 * freq_hz) * duration_ms / 1000;
    SysTick_Start(SystemCoreClock / (2 * freq_hz));
    for (uint32_t i = 0; i < half_periods; i++) {
        SysTick_WaitTick();
        PTB->PTOR = (1 << BUZZER_PIN);
    }
    SysTick_Stop();
    PTB->PCOR = (1 << BUZZER_PIN);
}

void TSI_Init(void) {
    SIM->SCGC5 |= SIM_SCGC5_TSI_MASK;
    TSI0->GENCS = TSI_GENCS_MODE(0)|TSI_GENCS_REFCHRG(4)|TSI_GENCS_DVOLT(0)|TSI_GENCS_EXTCHRG(7)|TSI_GENCS_PS(4)|TSI_GENCS_NSCN(15)|TSI_GENCS_TSIEN_MASK;
}
int TSI_Read(void) {
    TSI0->GENCS |= TSI_GENCS_EOSF_MASK; TSI0->DATA = TSI_DATA_TSICH(TSI_CH_MAIN) | TSI_DATA_SWTS_MASK;
    while(!(TSI0->GENCS & TSI_GENCS_EOSF_MASK));
    return (TSI0->DATA & TSI_DATA_TSICNT_MASK);
}

float Measure_Distance(void) {
    uint32_t duration = 0, timeout = 0;
    PTC->PCOR = (1 << TRIG_PIN); delay_us(2);
    PTC->PSOR = (1 << TRIG_PIN); delay_us(10);
    PTC->PCOR = (1 << TRIG_PIN);
    while (!(PTC->PDIR & (1 << ECHO_PIN))) if (++timeout > 30000) return 999.0f;
    while (PTC->PDIR & (1 << ECHO_PIN)) { duration++; delay_us(1); if (duration > 25000) return 999.0f; }
    return (float)duration * 0.055f;
}

/* Goertzel on two frequencies over the SAME samples, taken at exactly
   SAMPLING_RATE by SysTick. Uses the exact frequency (no rounding to an
   integer bin). Pass f_b = 0 to listen to one frequency only. */
void Goertzel_Pair(int f_a, int f_b, int num_samples, float *mag_a, float *mag_b) {
    float ca = 2.0f * cosf(2.0f * PI * f_a / SAMPLING_RATE);
    float cb = 2.0f * cosf(2.0f * PI * f_b / SAMPLING_RATE);
    float a1 = 0, a2 = 0, b1 = 0, b2 = 0;

    SysTick_Start(SystemCoreClock / SAMPLING_RATE);
    for (int i = 0; i < num_samples; i++) {
        SysTick_WaitTick();
        float x = (float)(ADC_Read() - MIC_DC_OFFSET);
        float a0 = ca * a1 - a2 + x; a2 = a1; a1 = a0;
        if (f_b) { float b0 = cb * b1 - b2 + x; b2 = b1; b1 = b0; }
    }
    SysTick_Stop();

    *mag_a = sqrtf(a1*a1 + a2*a2 - a1*a2*ca);
    if (mag_b) *mag_b = f_b ? sqrtf(b1*b1 + b2*b2 - b1*b2*cb) : 0.0f;
}

float Goertzel_Magnitude(int target_freq, int num_samples) {
    float m;
    Goertzel_Pair(target_freq, 0, num_samples, &m, 0);
    return m;
}

int Execute_Security_Game(void) {
    
    // --- PHASE 1: PASSWORD ---
    LCD_Clear(); LCD_Print("IDENTITY CHECK");
    UART_SendStr("AUTH REQUIRED: SEND PASS\r\n");

    password_received = 0;
    rx_index = 0;
    memset((char*)rx_buffer, 0, 32);

    while(1) {
        if (password_received) {
            password_received = 0;
            if (strcmp((char*)rx_buffer, PASSWORD) == 0) {   /* "12345" no longer passes */
                LCD_Clear(); LCD_Print("IDENTITY: OK");
                delay_ms(1000);
                break;
            } else {
                LCD_SetCursor(1,0); LCD_Print("INVALID KEY!  ");
                UART_SendStr("ACCESS DENIED. RETRY.\r\n");
                delay_ms(1000); LCD_SetCursor(1,0); LCD_Print("              ");
            }
            rx_index = 0;
        }
    }


    LCD_Clear(); LCD_Print("SENSOR ALIGN...");
    delay_ms(1000);

    int current_stage = 0; 
    int number_of = 30;
    int countdown = 30;

    while (current_stage < 3) {
        countdown = 30;
        number_of = 30;

        while (countdown > 0) {
            float d = Measure_Distance();

            LCD_SetCursor(0, 0);
            if(current_stage == 0)      LCD_Print("ALIGN: MID-RANGE");
            else if(current_stage == 1) LCD_Print("ALIGN: CLOSE-RNG");
            else if(current_stage == 2) LCD_Print("ALIGN: LONG-RNG ");

            countdown--;

            if (current_stage == 0 && d >= 5 && d < 10) { number_of--; }
            else if (current_stage == 1 && d >= 0 && d < 5) { number_of--; }
            else if (current_stage == 2 && d >= 10 && d < 30) { number_of--; }

            char timer_str[16];
            sprintf(timer_str, "T:%d z:%d   ", countdown, number_of);
            LCD_SetCursor(1, 0);
            LCD_Print(timer_str);

            delay_ms(25); 
        }

        LCD_SetCursor(1, 0);
        LCD_Print("CALCULATING...  ");
        delay_ms(250);

        int passed = 0;
        if (number_of <= 25) passed = 1;

        if (passed) {
            LCD_Clear(); LCD_Print("STAGE COMPLETE");
            delay_ms(1000);
            current_stage++; 
        } else {
            LCD_SetCursor(1, 0);
            LCD_Print("ALIGN FAILED! ");
            delay_ms(1000);
        }
    }

    LCD_Clear(); LCD_Print("ACCESS GRANTED");
    delay_ms(1000);
    return 1;
}

void Mode_Decode(void) {
    LCD_Clear(); LCD_Print("DECODE MODE");
    LCD_SetCursor(1,0); LCD_Print("SIGNAL SEARCH...");
    
    char temp_msg[MAX_MSG_LEN + 1];
    memset(temp_msg, 0, sizeof(temp_msg));

    int sync_high_count = 0;
    
    while(1) {
        if (Goertzel_Magnitude(1000, SYNC_SAMPLES) > GOERTZEL_THRESHOLD) {
            sync_high_count++;
            if(sync_high_count > 5) { 
                 LCD_Clear(); LCD_Print("SIGNAL LOCK!");
                 break; 
            }
        } else { sync_high_count = 0; }
    }

    // Wait for Falling Edge
    while(Goertzel_Magnitude(1000, SYNC_SAMPLES) > (GOERTZEL_THRESHOLD / 1.75));

    /* The low window ends about one window after the tone stopped, so wait out
       the rest of the 500 ms gap; the LCD write below takes ~1 ms. */
    LCD_SetCursor(1,0); LCD_Print("RECEIVING...    ");
    delay_ms(SYNC_GAP_MS - (SYNC_SAMPLES * 1000 / SAMPLING_RATE));

    int fib_idx = 0;
    int char_idx = 0;

    while (char_idx < MAX_MSG_LEN) {
        char current_char = 0;
        for (int b = 7; b >= 0; b--) {
            if (BIT_PRE_MS > 0) delay_ms(BIT_PRE_MS);

            /* Both candidate tones are measured on one 70 ms window inside the
               100 ms tone. Measuring them one after the other used to take
               ~220 ms, so m1 was read from the gap and the next bit. */
            int f0 = 400  + fib_seq[fib_idx] * 10;
            int f1 = 1200 + fib_seq[fib_idx] * 10;
            float m0, m1;
            Goertzel_Pair(f0, f1, BIT_SAMPLES, &m0, &m1);

            if (m1 > BIT_MIN_MAG && m1 > (m0 * BIT_RATIO)) {
                current_char |= (1 << b);
            }
            fib_idx = (fib_idx + 1) % FIB_LEN;
            
            int used = BIT_PRE_MS + GOERTZEL_MS;
            int remaining = BIT_SLOT_MS - used;
            if (remaining > 0) delay_ms(remaining);
        }
        
        if (current_char == 0) break; 
        temp_msg[char_idx++] = current_char;
        temp_msg[char_idx] = '\0';

        delay_ms(CHAR_GAP_MS);   /* the encoder pauses after every character */
    }

    LCD_Clear();
    LCD_Print("DATA CAPTURED.");
    LCD_SetCursor(1,0);
    LCD_Print("DECRYPTING...");
    delay_ms(2000); 

    if (Execute_Security_Game()) {
        LCD_Clear();
        LCD_Print("SECURE MSG: ");
        LCD_SetCursor(1,0);
        LCD_Print(temp_msg);
        
        // Wait user exit
        while(1) {
             if ((TSI_Read() - tsi_baseline) > TSI_THRESHOLD) break;
             delay_ms(100);
        }
    }
}

void Mode_Encode(void) {
    LCD_Clear(); LCD_Print("ENCODE MODE");
    delay_ms(1000);

    if (!Execute_Security_Game()) return;

    LCD_Clear(); LCD_Print("ENTER 4 CHARS:");
    UART_SendStr("ENTER MSG (4 CHARS + #/ENTER):\r\n");

    password_received = 0;
    rx_index = 0;
    memset((char*)rx_buffer, 0, 32);

    while (!password_received);
    
    strncpy((char*)secret_message, (char*)rx_buffer, MAX_MSG_LEN);
    secret_message[MAX_MSG_LEN] = '\0';

    LCD_Clear(); 
    LCD_Print("MSG READY.");
    LCD_SetCursor(1,0); 
    LCD_Print("TOUCH TO SEND>");
    while ((TSI_Read() - tsi_baseline) <= TSI_THRESHOLD) delay_ms(20);
    while ((TSI_Read() - tsi_baseline) >  TSI_THRESHOLD) delay_ms(20);
    LCD_Clear(); LCD_Print("TRANSMITTING...");
   
    LCD_SetCursor(1,0); LCD_Print("Tx: 1000 Hz (S)");
    Play_Tone(1000, 2000); 
    LCD_SetCursor(1,0); LCD_Print("Tx: WAIT...    ");
    delay_ms(SYNC_GAP_MS); 

    int fib_idx = 0;
    int len = strlen((char*)secret_message);
    char num_buf[10]; 
    
    for (int i = 0; i < len; i++) {
        char c = secret_message[i];
        for (int j = 7; j >= 0; j--) {
             int bit = (c >> j) & 1;
             int freq = (bit == 0) ? (400 + fib_seq[fib_idx]*10) : (1200 + fib_seq[fib_idx]*10);
             IntToString(freq, num_buf);
             LCD_SetCursor(1,0);
             LCD_Print("Tx: ");
             LCD_Print(num_buf);
             LCD_Print(" Hz    ");

             Play_Tone(freq, BIT_TONE_MS);
             delay_ms(BIT_GAP_MS);
             
             fib_idx = (fib_idx + 1) % FIB_LEN;
        }
        delay_ms(CHAR_GAP_MS);
    }
    
    LCD_Clear(); LCD_Print("SENT.");
    delay_ms(1000);
}

int main(void) {
    SIM->COPC = 0; 
    SystemCoreClockUpdate();   /* SysTick timing is derived from this */
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK | SIM_SCGC5_PORTC_MASK;

    PORTB->PCR[BUZZER_PIN] = PORT_PCR_MUX(1); PTB->PDDR |= (1 << BUZZER_PIN);
    PORTC->PCR[TRIG_PIN] = PORT_PCR_MUX(1); PTC->PDDR |= (1 << TRIG_PIN);
    PORTC->PCR[ECHO_PIN] = PORT_PCR_MUX(1); PTC->PDDR &= ~(1 << ECHO_PIN);
    
    UART1_Init();
    TSI_Init();
    LCD_Init();
    ADC_Init();
    
    tsi_baseline = TSI_Read();

    while(1) {
        LCD_Clear();
        LCD_Print("TOUCH: DECODE");
        LCD_SetCursor(1,0);
        LCD_Print("WAIT: ENCODE");

        int mode = 1; // Default Encode
        for (int i = 0; i < 30; i++) {
            if ((TSI_Read() - tsi_baseline) > TSI_THRESHOLD) {
                mode = 2; // Decode
                while((TSI_Read() - tsi_baseline) > TSI_THRESHOLD); // Wait release
                break;
            }
            delay_ms(100);
        }

        if (mode == 2) Mode_Decode();
        else Mode_Encode();
    }
}