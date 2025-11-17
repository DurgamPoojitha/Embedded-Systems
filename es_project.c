#include "stm32f4xx.h"
#include <stdio.h>
#include <string.h>

/* ---------------------- Pin Definitions ---------------------- */
// MQ-135 Gas Sensor (ADC)
#define MQ135_PORT      GPIOB
#define MQ135_PIN       0       // PB0 - ADC Channel 8

// LEDs
#define LED_RED_PORT      GPIOB
#define LED_RED_PIN       5     // PB5
#define LED_YELLOW_PORT   GPIOA
#define LED_YELLOW_PIN    2     // PA2
#define LED_GREEN_PORT    GPIOA
#define LED_GREEN_PIN     10    // PA10

// Buzzer
#define BUZZER_PORT     GPIOA
#define BUZZER_PIN      4       // PA4

// I2C LCD
#define I2C_SCL_PIN     6       // PB6
#define I2C_SDA_PIN     7       // PB7
#define I2C_PORT        GPIOB
#define LCD_ADDR        0x27

/* CO2 Detection Thresholds based on ADC change from baseline */
#define CO2_INCREASE_MODERATE   50   // Moderate CO2 increase
#define CO2_INCREASE_POOR       100  // Poor - High CO2
#define CO2_INCREASE_HAZARD     150  // Hazardous - Very High CO2

#define SAMPLE_COUNT 10
#define MOVING_AVG_SIZE 5

#define UP_DEBOUNCE_COUNT 2    // Fast detect worsening
#define DOWN_DEBOUNCE_COUNT 4  // Slower settle improving

/* ---------------------- Air Quality States ---------------------- */
typedef enum {
    AQI_GOOD,
    AQI_MODERATE,
    AQI_POOR,
    AQI_HAZARD
} AirQualityState;

/* ---------------------- Moving Average Filter Variables ---------------------- */
uint16_t adc_samples[MOVING_AVG_SIZE] = {0};
uint8_t sample_index = 0;

/* ---------------------- Function Prototypes ---------------------- */
void Delay_ms(volatile uint32_t ms);
void Delay_us(volatile uint32_t us);
void GPIO_Init(void);
void ADC_Init(void);
uint16_t ADC_Read(void);
uint16_t Moving_Average_ADC(uint16_t new_sample);
uint16_t Get_Baseline(void);
uint16_t ADC_To_CO2_Approx(uint16_t adc_baseline, uint16_t adc_current);
void I2C_Init(void);
void I2C_Start(void);
void I2C_Stop(void);
void I2C_Write(uint8_t data);
void I2C_Address(uint8_t address);
void LCD_Send(uint8_t data, uint8_t mode);
void LCD_Command(uint8_t cmd);
void LCD_Data(uint8_t data);
void LCD_Init(void);
void LCD_Clear(void);
void LCD_SetCursor(uint8_t row, uint8_t col);
void LCD_Print(char* str);
void Set_LED(uint8_t red, uint8_t yellow, uint8_t green);
void Set_Buzzer(uint8_t state);
AirQualityState Determine_AQI_State(int16_t adc_diff);

/* ---------------------- Delay Functions ---------------------- */
void Delay_ms(volatile uint32_t ms) {
    for(volatile uint32_t i = 0; i < ms * 4000; i++) {
        __NOP();
    }
}

void Delay_us(volatile uint32_t us) {
    for(volatile uint32_t i = 0; i < us * 4; i++) {
        __NOP();
    }
}

/* ---------------------- GPIO Initialization ---------------------- */
void GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    
    GPIOB->MODER |= (3U << (MQ135_PIN * 2));
    
    GPIOB->MODER &= ~(3U << (LED_RED_PIN * 2));
    GPIOB->MODER |= (1U << (LED_RED_PIN * 2));
    
    GPIOA->MODER &= ~(3U << (LED_YELLOW_PIN * 2));
    GPIOA->MODER |= (1U << (LED_YELLOW_PIN * 2));
    
    GPIOA->MODER &= ~(3U << (LED_GREEN_PIN * 2));
    GPIOA->MODER |= (1U << (LED_GREEN_PIN * 2));
    
    GPIOA->MODER &= ~(3U << (BUZZER_PIN * 2));
    GPIOA->MODER |= (1U << (BUZZER_PIN * 2));
    
    GPIOB->MODER &= ~((3U << (I2C_SCL_PIN * 2)) | (3U << (I2C_SDA_PIN * 2)));
    GPIOB->MODER |= (2U << (I2C_SCL_PIN * 2)) | (2U << (I2C_SDA_PIN * 2));
    
    GPIOB->AFR[0] &= ~((0xFU << (I2C_SCL_PIN * 4)) | (0xFU << (I2C_SDA_PIN * 4)));
    GPIOB->AFR[0] |= (4U << (I2C_SCL_PIN * 4)) | (4U << (I2C_SDA_PIN * 4));
    
    GPIOB->OTYPER |= (1U << I2C_SCL_PIN) | (1U << I2C_SDA_PIN);
    GPIOB->PUPDR &= ~((3U << (I2C_SCL_PIN * 2)) | (3U << (I2C_SDA_PIN * 2)));
    GPIOB->PUPDR |= (1U << (I2C_SCL_PIN * 2)) | (1U << (I2C_SDA_PIN * 2));
    GPIOB->OSPEEDR |= (3U << (I2C_SCL_PIN * 2)) | (3U << (I2C_SDA_PIN * 2));
}

/* ---------------------- ADC Functions ---------------------- */
void ADC_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC->CCR &= ~ADC_CCR_ADCPRE;
    ADC1->CR1 &= ~ADC_CR1_RES;
    ADC1->SMPR2 &= ~ADC_SMPR2_SMP8;
    ADC1->SMPR2 |= (4U << 24);
    ADC1->SQR1 &= ~ADC_SQR1_L;
    ADC1->SQR3 = 8;
    ADC1->CR2 |= ADC_CR2_ADON;
    Delay_ms(1);
}

uint16_t ADC_Read(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while(!(ADC1->SR & ADC_SR_EOC));
    return ADC1->DR;
}

/* ---------------------- Moving Average Filter ---------------------- */
uint16_t Moving_Average_ADC(uint16_t new_sample) {
    adc_samples[sample_index] = new_sample;
    sample_index = (sample_index + 1) % MOVING_AVG_SIZE;

    uint32_t sum = 0;
    for(uint8_t i=0; i<MOVING_AVG_SIZE; i++) {
        sum += adc_samples[i];
    }
    return (uint16_t)(sum / MOVING_AVG_SIZE);
}

uint16_t Get_Baseline(void) {
    uint32_t sum = 0;
    uint8_t i;
    for(i = 0; i < 20; i++) {
        sum += ADC_Read();
        Delay_ms(100);
    }
    return (uint16_t)(sum / 20);
}

// Convert ADC difference to approximate CO2 ppm
uint16_t ADC_To_CO2_Approx(uint16_t adc_baseline, uint16_t adc_current) {
    int16_t diff;
    uint16_t co2_ppm;
    
    if(adc_current > adc_baseline) {
        diff = adc_current - adc_baseline;
    } else {
        diff = adc_baseline - adc_current;
    }
    
    co2_ppm = 400 + (diff * 10);
    if(co2_ppm > 5000) co2_ppm = 5000;
    
    return co2_ppm;
}

/* ---------------------- I2C Functions ---------------------- */
void I2C_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    I2C1->CR1 &= ~I2C_CR1_PE;
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;
    I2C1->CR2 = 16;
    I2C1->CCR = 80;
    I2C1->TRISE = 17;
    I2C1->CR1 |= I2C_CR1_PE;
}

void I2C_Start(void) {
    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));
}

void I2C_Stop(void) {
    I2C1->CR1 |= I2C_CR1_STOP;
}

void I2C_Write(uint8_t data) {
    I2C1->DR = data;
    while(!(I2C1->SR1 & I2C_SR1_TXE));
}

void I2C_Address(uint8_t address) {
    I2C1->DR = address;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));
    (void)I2C1->SR2;
}

/* ---------------------- LCD Functions ---------------------- */
void LCD_Send(uint8_t data, uint8_t mode) {
    uint8_t high = data & 0xF0;
    uint8_t low = (data << 4) & 0xF0;
    
    I2C_Start();
    I2C_Address(LCD_ADDR << 1);
    I2C_Write(high | mode | 0x0C);
    Delay_us(1);
    I2C_Write(high | mode | 0x08);
    Delay_us(50);
    I2C_Write(low | mode | 0x0C);
    Delay_us(1);
    I2C_Write(low | mode | 0x08);
    Delay_us(50);
    I2C_Stop();
}

void LCD_Command(uint8_t cmd) {
    LCD_Send(cmd, 0);
}

void LCD_Data(uint8_t data) {
    LCD_Send(data, 1);
}

void LCD_Init(void) {
    Delay_ms(50);
    LCD_Command(0x33);
    Delay_ms(5);
    LCD_Command(0x32);
    Delay_ms(5);
    LCD_Command(0x28);
    Delay_ms(1);
    LCD_Command(0x0C);
    Delay_ms(1);
    LCD_Command(0x06);
    Delay_ms(1);
    LCD_Command(0x01);
    Delay_ms(2);
}

void LCD_Clear(void) {
    LCD_Command(0x01);
    Delay_ms(2);
}

void LCD_SetCursor(uint8_t row, uint8_t col) {
    uint8_t addr = (row == 0) ? (0x80 + col) : (0xC0 + col);
    LCD_Command(addr);
}

void LCD_Print(char* str) {
    while(*str) {
        LCD_Data(*str++);
    }
}

/* ---------------------- LED and Buzzer Control ---------------------- */
void Set_LED(uint8_t red, uint8_t yellow, uint8_t green) {
    if(red) 
        GPIOB->BSRR = (1U << LED_RED_PIN);
    else 
        GPIOB->BSRR = (1U << (LED_RED_PIN + 16));
    
    if(yellow) 
        GPIOA->BSRR = (1U << LED_YELLOW_PIN);
    else 
        GPIOA->BSRR = (1U << (LED_YELLOW_PIN + 16));
    
    if(green) 
        GPIOA->BSRR = (1U << LED_GREEN_PIN);
    else 
        GPIOA->BSRR = (1U << (LED_GREEN_PIN + 16));
}

void Set_Buzzer(uint8_t state) {
    if(state) 
        GPIOA->BSRR = (1U << BUZZER_PIN);
    else 
        GPIOA->BSRR = (1U << (BUZZER_PIN + 16));
}

/* ---------------------- Air Quality State Determination ---------------------- */
AirQualityState Determine_AQI_State(int16_t adc_diff) {
    if(adc_diff > CO2_INCREASE_HAZARD) return AQI_HAZARD;
    else if(adc_diff > CO2_INCREASE_POOR) return AQI_POOR;
    else if(adc_diff > CO2_INCREASE_MODERATE) return AQI_MODERATE;
    else return AQI_GOOD;
}

/* ---------------------- Main Function ---------------------- */
int main(void) {
    char buffer[32];
    uint16_t raw_adc_value, smooth_adc_value, adc_baseline;
    uint16_t co2_ppm;
    int16_t adc_diff;
    uint8_t countdown;
    uint8_t blink_count;

    /* Debounced state machine variables */
    AirQualityState current_state = AQI_GOOD;
    AirQualityState target_state = AQI_GOOD;
    uint8_t debounce_count = 0;

    GPIO_Init();
    ADC_Init();
    I2C_Init();
    Delay_ms(100);
    LCD_Init();

    LCD_Clear();
    LCD_SetCursor(0, 0);
    LCD_Print("CO2 Monitor");
    LCD_SetCursor(1, 0);
    LCD_Print("Initializing");
    Delay_ms(2000);

    for(countdown = 10; countdown > 0; countdown--) {
        LCD_Clear();
        LCD_SetCursor(0, 0);
        LCD_Print("Warming up...");
        LCD_SetCursor(1, 0);
        LCD_Print("Wait: ");
        sprintf(buffer, "%d ", countdown);
        LCD_Print(buffer);
        Delay_ms(1000);
    }

    LCD_Clear();
    LCD_SetCursor(0, 0);
    LCD_Print("Calibrating...");
    LCD_SetCursor(1, 0);
    LCD_Print("");

    adc_baseline = Get_Baseline();

    LCD_Clear();
    LCD_SetCursor(0, 0);
    LCD_Print("Baseline ADC:");
    LCD_SetCursor(1, 0);
    sprintf(buffer, "%d", adc_baseline);
    LCD_Print(buffer);
    Delay_ms(2000);

    LCD_Clear();
    LCD_SetCursor(0, 0);
    LCD_Print("Ready!");
    LCD_SetCursor(1, 0);
    LCD_Print("Blow to test");
    Delay_ms(2000);

    while(1) {
        raw_adc_value = ADC_Read();
        smooth_adc_value = Moving_Average_ADC(raw_adc_value);

        co2_ppm = ADC_To_CO2_Approx(adc_baseline, smooth_adc_value);

        if(smooth_adc_value > adc_baseline) {
            adc_diff = smooth_adc_value - adc_baseline;
        } else {
            adc_diff = adc_baseline - smooth_adc_value;
        }

        AirQualityState new_state = Determine_AQI_State(adc_diff);

        if(new_state != target_state) {
            target_state = new_state;
            debounce_count = 0;
        } else {
            debounce_count++;
        }

        uint8_t required_count = (target_state > current_state) ? UP_DEBOUNCE_COUNT : DOWN_DEBOUNCE_COUNT;

        if(debounce_count >= required_count) {
            if(current_state != target_state) {
                if(current_state < target_state) current_state++;
                else current_state--;

                switch(current_state) {
                    case AQI_GOOD:
                        Set_LED(0, 0, 1);
                        Set_Buzzer(0);
                        break;
                    case AQI_MODERATE:
                        Set_LED(0, 1, 0);
                        Set_Buzzer(0);
                        break;
                    case AQI_POOR:
                        Set_LED(1, 1, 0);
                        Set_Buzzer(0);
                        break;
                    case AQI_HAZARD:
                        for(blink_count = 0; blink_count < 3; blink_count++) {
                            Set_LED(1, 0, 0);
                            Set_Buzzer(1);
                            Delay_ms(200);
                            Set_LED(0, 0, 0);
                            Set_Buzzer(0);
                            Delay_ms(200);
                        }
                        break;
                }
            }
            debounce_count = 0;
        }

        LCD_Clear();
        LCD_SetCursor(0, 0);
        LCD_Print("ADC:");
        sprintf(buffer, "%d D:%d", smooth_adc_value, adc_diff);
        LCD_Print(buffer);

        LCD_SetCursor(1, 0);
        LCD_Print("CO2:");
        sprintf(buffer, "%d ppm ", co2_ppm);
        LCD_Print(buffer);

        Delay_ms(200);
    }
}
