#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdlib.h>
#include <string.h>

#define MPU_ADDR         0x68
#define OLED_ADDR        0x3C
#define MPU_PWR_MGMT_1   0x6B
#define MPU_ACCEL_ZOUT_H 0x3F
#define MPU_WHO_AM_I     0x75
#define OLED_CMD         0x00
#define OLED_DATA        0x40

#define ENC_CLK_BIT      PE4
#define ENC_DT_BIT       PE5
#define ENC_SW_BIT       PG5
#define BUZZER_BIT       PE3

#define UPPER_THRESHOLD  1300
#define LOWER_THRESHOLD  700
#define DROP_THRESHOLD   2500

#define OLED_WIDTH       128
#define OLED_HEIGHT      64
#define OLED_PAGES       8

volatile int16_t repCount   = 0;
int16_t          targetReps = 10;

typedef enum { PHASE_IDLE, PHASE_UP, PHASE_DOWN } Phase;
volatile Phase currentPhase = PHASE_IDLE;

volatile int16_t encoderPos     = 0;
int16_t          lastEncoderPos = 0;

volatile uint32_t msCounter = 0;
uint32_t lastRepTime        = 0;
uint32_t repInterval        = 0;

volatile uint8_t settingTarget = 1;
volatile uint8_t setCompleted  = 0;

int32_t  displayAccel  = 0;
uint32_t totalInterval = 0;
uint32_t setStartTime  = 0;

uint8_t oledBuffer[OLED_WIDTH * OLED_PAGES];

typedef struct {
    uint8_t ascii;
    uint8_t data[5];
} GlyphEntry;

static const GlyphEntry glyphs[] = {
    { ' ',  {0x00,0x00,0x00,0x00,0x00} },
    { '!',  {0x00,0x00,0x5F,0x00,0x00} },
    { '(',  {0x00,0x1C,0x22,0x41,0x00} },
    { ')',  {0x00,0x41,0x22,0x1C,0x00} },
    { '-',  {0x08,0x08,0x08,0x08,0x08} },
    { '.',  {0x00,0x60,0x60,0x00,0x00} },
    { '/',  {0x20,0x10,0x08,0x04,0x02} },
    { '0',  {0x3E,0x51,0x49,0x45,0x3E} },
    { '1',  {0x00,0x42,0x7F,0x40,0x00} },
    { '2',  {0x42,0x61,0x51,0x49,0x46} },
    { '3',  {0x21,0x41,0x45,0x4B,0x31} },
    { '4',  {0x18,0x14,0x12,0x7F,0x10} },
    { '5',  {0x27,0x45,0x45,0x45,0x39} },
    { '6',  {0x3C,0x4A,0x49,0x49,0x30} },
    { '7',  {0x01,0x71,0x09,0x05,0x03} },
    { '8',  {0x36,0x49,0x49,0x49,0x36} },
    { '9',  {0x06,0x49,0x49,0x29,0x1E} },
    { ':',  {0x00,0x36,0x36,0x00,0x00} },
    { 'A',  {0x7E,0x11,0x11,0x11,0x7E} },
    { 'B',  {0x7F,0x49,0x49,0x49,0x36} },
    { 'C',  {0x3E,0x41,0x41,0x41,0x22} },
    { 'D',  {0x7F,0x41,0x41,0x22,0x1C} },
    { 'E',  {0x7F,0x49,0x49,0x49,0x41} },
    { 'F',  {0x7F,0x09,0x09,0x09,0x01} },
    { 'H',  {0x7F,0x08,0x08,0x08,0x7F} },
    { 'K',  {0x7F,0x08,0x14,0x22,0x41} },
    { 'L',  {0x7F,0x40,0x40,0x40,0x40} },
    { 'M',  {0x7F,0x02,0x04,0x02,0x7F} },
    { 'O',  {0x3E,0x41,0x41,0x41,0x3E} },
    { 'P',  {0x7F,0x09,0x09,0x09,0x06} },
    { 'R',  {0x7F,0x09,0x19,0x29,0x46} },
    { 'S',  {0x46,0x49,0x49,0x49,0x31} },
    { 'T',  {0x01,0x01,0x7F,0x01,0x01} },
    { 'U',  {0x3F,0x40,0x40,0x40,0x3F} },
    { 'W',  {0x3F,0x40,0x38,0x40,0x3F} },
    { 'Y',  {0x03,0x04,0x78,0x04,0x03} },
    { 'Z',  {0x61,0x51,0x49,0x45,0x43} },
    { '|',  {0x00,0x00,0x7F,0x00,0x00} },
    { 'a',  {0x20,0x54,0x54,0x54,0x78} },
    { 'c',  {0x38,0x44,0x44,0x44,0x20} },
    { 'd',  {0x38,0x44,0x44,0x48,0x7F} },
    { 'e',  {0x38,0x54,0x54,0x54,0x18} },
    { 'f',  {0x08,0x7E,0x09,0x01,0x02} },
    { 'g',  {0x08,0x14,0x54,0x54,0x3C} },
    { 'h',  {0x7F,0x08,0x04,0x04,0x78} },
    { 'i',  {0x00,0x44,0x7D,0x40,0x00} },
    { 'k',  {0x00,0x7F,0x10,0x28,0x44} },
    { 'l',  {0x00,0x41,0x7F,0x40,0x00} },
    { 'm',  {0x7C,0x04,0x18,0x04,0x78} },
    { 'n',  {0x7C,0x08,0x04,0x04,0x78} },
    { 'p',  {0x7C,0x14,0x14,0x14,0x08} },
    { 'r',  {0x7C,0x08,0x04,0x04,0x08} },
    { 's',  {0x48,0x54,0x54,0x54,0x20} },
    { 't',  {0x04,0x3F,0x44,0x40,0x20} },
    { 'v',  {0x1C,0x20,0x40,0x20,0x1C} },
    { 'y',  {0x0C,0x50,0x50,0x50,0x3C} },
    { 'z',  {0x44,0x64,0x54,0x4C,0x44} },
};

#define GLYPH_COUNT (sizeof(glyphs) / sizeof(glyphs[0]))

static const uint8_t* find_glyph(char c) {
    for (uint8_t i = 0; i < GLYPH_COUNT; i++) {
        if (glyphs[i].ascii == (uint8_t)c) return glyphs[i].data;
    }
    return glyphs[0].data;
}

void usart_init(void) {
    UBRR0H = 0;
    UBRR0L = 103;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void usart_putchar(char c) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

void usart_print(const char *str) {
    while (*str) usart_putchar(*str++);
}

void usart_println(const char *str) {
    usart_print(str);
    usart_putchar('\r');
    usart_putchar('\n');
}

void usart_print_int(int16_t val) {
    char buf[8];
    itoa(val, buf, 10);
    usart_print(buf);
}

void timer1_init(void) {
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS10);
    OCR1A  = 15999;
    TIMSK1 = (1 << OCIE1A);
}

ISR(TIMER1_COMPA_vect) {
    msCounter++;
}

uint32_t millis_get(void) {
    uint32_t val;
    cli();
    val = msCounter;
    sei();
    return val;
}

void delay_ms(uint16_t ms) {
    uint32_t start = millis_get();
    while ((millis_get() - start) < ms);
}

void i2c_init(void) {
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

uint8_t i2c_start(uint8_t address) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    if ((TWSR & 0xF8) != 0x08) return 1;
    TWDR = (address << 1) | 0;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    if ((TWSR & 0xF8) != 0x18) return 1;
    return 0;
}

uint8_t i2c_start_read(uint8_t address) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    if ((TWSR & 0xF8) != 0x08) return 1;
    TWDR = (address << 1) | 1;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    if ((TWSR & 0xF8) != 0x40) return 1;
    return 0;
}

void i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

uint8_t i2c_read_ack(void) {
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

uint8_t i2c_read_nack(void) {
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

void i2c_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    while (TWCR & (1 << TWSTO));
}

void mpu_write_reg(uint8_t reg, uint8_t val) {
    i2c_start(MPU_ADDR);
    i2c_write(reg);
    i2c_write(val);
    i2c_stop();
}

uint8_t mpu_read_reg(uint8_t reg) {
    i2c_start(MPU_ADDR);
    i2c_write(reg);
    i2c_stop();
    i2c_start_read(MPU_ADDR);
    uint8_t val = i2c_read_nack();
    i2c_stop();
    return val;
}

void mpu_init(void) {
    mpu_write_reg(MPU_PWR_MGMT_1, 0x00);
    _delay_ms(100);
}

uint8_t mpu_check(void) {
    return (mpu_read_reg(MPU_WHO_AM_I) == 0x68);
}

int16_t mpu_read_z(void) {
    i2c_start(MPU_ADDR);
    i2c_write(MPU_ACCEL_ZOUT_H);
    i2c_stop();
    i2c_start_read(MPU_ADDR);
    uint8_t hi = i2c_read_ack();
    uint8_t lo = i2c_read_nack();
    i2c_stop();
    return (int16_t)((hi << 8) | lo);
}

int32_t mpu_to_mg(int16_t raw) {
    return ((int32_t)raw * 1000) / 16384;
}

void oled_cmd(uint8_t cmd) {
    i2c_start(OLED_ADDR);
    i2c_write(OLED_CMD);
    i2c_write(cmd);
    i2c_stop();
}

void oled_init(void) {
    _delay_ms(100);
    oled_cmd(0xAE);
    oled_cmd(0xD5); oled_cmd(0x80);
    oled_cmd(0xA8); oled_cmd(0x3F);
    oled_cmd(0xD3); oled_cmd(0x00);
    oled_cmd(0x40);
    oled_cmd(0x8D); oled_cmd(0x14);
    oled_cmd(0x20); oled_cmd(0x00);
    oled_cmd(0xA1);
    oled_cmd(0xC8);
    oled_cmd(0xDA); oled_cmd(0x12);
    oled_cmd(0x81); oled_cmd(0xCF);
    oled_cmd(0xD9); oled_cmd(0xF1);
    oled_cmd(0xDB); oled_cmd(0x40);
    oled_cmd(0xA4);
    oled_cmd(0xA6);
    oled_cmd(0xAF);
}

void oled_clear_buffer(void) {
    memset(oledBuffer, 0, sizeof(oledBuffer));
}

void oled_flush(void) {
    oled_cmd(0x21); oled_cmd(0); oled_cmd(127);
    oled_cmd(0x22); oled_cmd(0); oled_cmd(7);
    for (uint16_t i = 0; i < sizeof(oledBuffer); i++) {
        i2c_start(OLED_ADDR);
        i2c_write(OLED_DATA);
        i2c_write(oledBuffer[i]);
        i2c_stop();
    }
}

void oled_draw_pixel(uint8_t x, uint8_t y, uint8_t on) {
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;
    uint16_t idx = x + (y / 8) * OLED_WIDTH;
    if (on) oledBuffer[idx] |=  (1 << (y % 8));
    else    oledBuffer[idx] &= ~(1 << (y % 8));
}

void oled_draw_char(uint8_t x, uint8_t y, char c, uint8_t scale) {
    const uint8_t *g = find_glyph(c);
    for (uint8_t col = 0; col < 5; col++) {
        for (uint8_t row = 0; row < 7; row++) {
            if (g[col] & (1 << row)) {
                for (uint8_t sy = 0; sy < scale; sy++)
                    for (uint8_t sx = 0; sx < scale; sx++)
                        oled_draw_pixel(x+col*scale+sx, y+row*scale+sy, 1);
            }
        }
    }
}

void oled_draw_string(uint8_t x, uint8_t y, const char *str, uint8_t scale) {
    while (*str) {
        oled_draw_char(x, y, *str++, scale);
        x += (5 + 1) * scale;
    }
}

void oled_draw_int(uint8_t x, uint8_t y, int16_t val, uint8_t scale) {
    char buf[8];
    itoa(val, buf, 10);
    oled_draw_string(x, y, buf, scale);
}

ISR(INT4_vect) {
    if (PINE & (1 << ENC_DT_BIT)) {
        encoderPos++;
    } else {
        encoderPos--;
    }
}

void buzzer_confirm(void) {
    PORTE |=  (1 << BUZZER_BIT);
    delay_ms(80);
    PORTE &= ~(1 << BUZZER_BIT);
}

void buzzer_warning(void) {
    for (uint8_t i = 0; i < 3; i++) {
        PORTE |=  (1 << BUZZER_BIT);
        delay_ms(100);
        PORTE &= ~(1 << BUZZER_BIT);
        delay_ms(100);
    }
}

void buzzer_complete(void) {
    PORTE |=  (1 << BUZZER_BIT);
    delay_ms(600);
    PORTE &= ~(1 << BUZZER_BIT);
}

void show_splash(void) {
    oled_clear_buffer();
    oled_draw_string(10, 10, "Smart Weight", 1);
    oled_draw_string(20, 24, "Tracker", 1);
    oled_draw_string(5,  40, "COMP 3328", 1);
    oled_flush();
    delay_ms(2000);
}

void show_target_screen(void) {
    oled_clear_buffer();
    oled_draw_string(5,  0,  "Hedef Rep:", 1);
    oled_draw_int(40,   18, targetReps, 3);
    oled_draw_string(0, 54, "Cevir:Ayarla Bas:Baslat", 1);
    oled_flush();
}

void show_workout_screen(void) {
    oled_clear_buffer();
    oled_draw_string(0,  0,  "REP:", 1);
    oled_draw_int(0,    10, repCount,   3);
    oled_draw_string(72, 0, "HDF:", 1);
    oled_draw_int(72,   10, targetReps, 2);
    oled_draw_string(0, 38, "ACC:", 1);
    char abuf[12];
    ltoa(displayAccel, abuf, 10);
    oled_draw_string(26, 38, abuf, 1);
    oled_draw_string(26 + (uint8_t)(strlen(abuf) * 6), 38, "mg", 1);
    oled_draw_string(0, 54, "T:", 1);
    if (repInterval > 0) {
        char buf[8];
        itoa((uint16_t)(repInterval / 1000), buf, 10);
        oled_draw_string(14, 54, buf, 1);
        oled_draw_string(14 + strlen(buf)*6, 54, "s", 1);
    } else {
        oled_draw_string(14, 54, "--", 1);
    }
    oled_flush();
}

void show_completed_screen(void) {
    buzzer_complete();
    oled_clear_buffer();
    oled_draw_string(34, 0, "SET TAMAM!", 1);
    oled_draw_string(0, 12, "REP:", 1);
    oled_draw_int(28, 12, repCount, 1);
    if (repCount > 0) {
        char buf[12];
        uint32_t avgMs = totalInterval / (uint32_t)repCount;
        uint32_t totMs = lastRepTime - setStartTime;
        uint8_t  dec   = (uint8_t)((avgMs % 1000) / 100);
        oled_draw_string(0, 26, "ORT:", 1);
        itoa((uint16_t)(avgMs / 1000), buf, 10);
        uint8_t xpos = 28 + (uint8_t)(strlen(buf) * 6);
        oled_draw_string(28, 26, buf, 1);
        oled_draw_string(xpos, 26, ".", 1);
        itoa(dec, buf, 10);
        oled_draw_string(xpos + 6, 26, buf, 1);
        oled_draw_string(xpos + 12, 26, "s", 1);
        oled_draw_string(0, 40, "SURE:", 1);
        itoa((uint16_t)(totMs / 1000), buf, 10);
        oled_draw_string(34, 40, buf, 1);
        oled_draw_string(34 + (uint8_t)(strlen(buf) * 6), 40, "s", 1);
    }
    oled_draw_string(0, 54, "Bas: Yeniden", 1);
    oled_flush();
}

void detect_rep(int32_t z_mg) {
    if (z_mg > DROP_THRESHOLD) {
        buzzer_warning();
        return;
    }
    if (z_mg > UPPER_THRESHOLD && currentPhase != PHASE_UP) {
        currentPhase = PHASE_UP;
        displayAccel = z_mg;
    } else if (currentPhase == PHASE_UP && z_mg > UPPER_THRESHOLD && z_mg > displayAccel) {
        displayAccel = z_mg;
    } else if (z_mg < LOWER_THRESHOLD && currentPhase == PHASE_UP) {
        currentPhase = PHASE_DOWN;
        repCount++;
        uint32_t now  = millis_get();
        repInterval   = now - lastRepTime;
        totalInterval += repInterval;
        lastRepTime   = now;
        buzzer_confirm();
        show_workout_screen();
        if (repCount >= targetReps) {
            setCompleted = 1;
            show_completed_screen();
        }
    }
}

void setup(void) {
    cli();

    DDRE  &= ~((1 << ENC_CLK_BIT) | (1 << ENC_DT_BIT));
    PORTE |=  ((1 << ENC_CLK_BIT) | (1 << ENC_DT_BIT));
    DDRG  &= ~(1 << ENC_SW_BIT);
    PORTG |=  (1 << ENC_SW_BIT);
    DDRE  |=  (1 << BUZZER_BIT);
    PORTE &= ~(1 << BUZZER_BIT);

    usart_init();
    timer1_init();
    i2c_init();

    EICRB |=  (1 << ISC41);
    EICRB &= ~(1 << ISC40);
    EIMSK |=  (1 << INT4);

    sei();

    if (!mpu_check()) {
        usart_println("MPU-6050 HATA!");
        while (1);
    }
    mpu_init();
    usart_println("MPU-6050 OK");

    oled_init();
    usart_println("OLED OK");

    show_splash();
    show_target_screen();
    usart_println("Sistem hazir.");
}

void loop(void) {
    if (settingTarget) {
        if (encoderPos != lastEncoderPos) {
            int16_t delta  = encoderPos - lastEncoderPos;
            lastEncoderPos = encoderPos;
            targetReps    += delta;
            if (targetReps < 1)  targetReps = 1;
            if (targetReps > 30) targetReps = 30;
            show_target_screen();
        }
        if (!(PING & (1 << ENC_SW_BIT))) {
            delay_ms(200);
            settingTarget = 0;
            repCount      = 0;
            setCompleted  = 0;
            currentPhase  = PHASE_IDLE;
            lastRepTime   = millis_get();
            setStartTime  = lastRepTime;
            totalInterval = 0;
            displayAccel  = 0;
            show_workout_screen();
        }
        return;
    }

    if (setCompleted) {
        if (!(PING & (1 << ENC_SW_BIT))) {
            delay_ms(200);
            repCount       = 0;
            setCompleted   = 0;
            settingTarget  = 1;
            encoderPos     = 0;
            lastEncoderPos = 0;
            show_target_screen();
        }
        return;
    }

    int16_t raw_z = mpu_read_z();
    int32_t z_mg  = mpu_to_mg(raw_z);
    detect_rep(z_mg);

    char buf[12];
    usart_print("Z(mg): ");
    ltoa(z_mg, buf, 10);
    usart_print(buf);
    usart_print(" | Rep: ");
    usart_print_int(repCount);
    usart_print("/");
    usart_print_int(targetReps);
    usart_println("");

    delay_ms(50);
}
