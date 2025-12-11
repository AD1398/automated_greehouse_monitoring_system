// STM32F401CCU6 - DHT11 & LDR with LCD Display
// DHT11 on PA0, On-board LED on PC13, I2C LCD on PB6/PB7
// LDR on PA1 (ADC1_IN1)
// Temp >= Threshold: PA9 = HIGH, PC13 = ON, PA10 = Unchanged
// Temp < Threshold:  PA9 = LOW,  PC13 = OFF, PA10 = HIGH
// System Clock: 84MHz (PLL from HSE 25MHz)

#include "stm32f401xc.h"
#include "core_cm4.h" // Required for DWT
#include "stdio.h"

// --- Thresholds ---
#define TEMP_THRESHOLD 28   // Temperature threshold in Celsius
#define LDR_THRESHOLD 1800
#define HUM_THRESHOLD 80   // example humidity threshold (%)

// --- I2C Address ---
#define PCF8574_ADDR 0x4E   // Confirmed address for PCF8574 backpack (0x27 << 1)

// --- Global variables ---
volatile uint8_t dht11_data[5];
volatile int8_t temp_int;
volatile uint8_t temp_dec, hum_int, hum_dec;
volatile uint8_t sensor_status = 0;
volatile uint16_t ldr_value = 0;

// --- Delay Functions ---
void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < cycles);
}

void delay_ms(uint32_t ms) {
    for(uint32_t i = 0; i < ms; i++) {
        delay_us(1000);
    }
}

// --- System Initialization ---
void SystemClock_Config(void) {
    RCC->CR |= RCC_CR_HSEON;
    while(!(RCC->CR & RCC_CR_HSERDY));

    FLASH->ACR = FLASH_ACR_LATENCY_2WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    RCC->PLLCFGR = (25 << RCC_PLLCFGR_PLLM_Pos) |
                   (336 << RCC_PLLCFGR_PLLN_Pos) |
                   (1 << RCC_PLLCFGR_PLLP_Pos) |
                   RCC_PLLCFGR_PLLSRC_HSE;

    RCC->CR |= RCC_CR_PLLON;
    while(!(RCC->CR & RCC_CR_PLLRDY));

    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2;
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1;

    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

    SystemCoreClock = 84000000;
}

void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOAEN;

    // --- On-board LED (PC13) as Output ---
    GPIOC->MODER &= ~(3U << (13 * 2));
    GPIOC->MODER |= (1U << (13 * 2));
    GPIOC->OTYPER &= ~(1U << 13);
    GPIOC->OSPEEDR |= (3U << (13 * 2));

    // --- DHT11 Pin (PA0) as Input ---
    GPIOA->MODER &= ~(3U << (0 * 2));
    GPIOA->PUPDR &= ~(3U << (0 * 2));

    // --- LDR Pin (PA1) as Analog Input ---
    GPIOA->MODER |= (3U << (1 * 2));
    GPIOA->PUPDR &= ~(3U << (1 * 2));

    // --- Temp Control Pin (PA9) as Output ---
    GPIOA->MODER &= ~(3U << (9 * 2));
    GPIOA->MODER |= (1U << (9 * 2));
    GPIOA->OTYPER &= ~(1U << 9);
    GPIOA->OSPEEDR |= (3U << (9 * 2));

    // --- Temp Control Pin (PA10) as Output ---
    GPIOA->MODER &= ~(3U << (10 * 2));
    GPIOA->MODER |= (1U << (10 * 2));
    GPIOA->OTYPER &= ~(1U << 10);
    GPIOA->OSPEEDR |= (3U << (10 * 2));
}

// --- ADC Initialization and Reading ---
void ADC1_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->CR2 &= ~ADC_CR2_ADON;
    ADC->CCR = 0;
    ADC1->CR1 = 0;
    ADC1->CR2 = 0;
    ADC1->SQR1 = 0;
    ADC1->SQR3 = 1;
    ADC1->CR2 |= ADC_CR2_ADON;
    delay_us(10);
}

uint16_t ADC1_Read(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC));
    return (uint16_t)ADC1->DR;
}

// --- DHT11 Pin Control ---
void DHT11_Pin_Output(void) {
    GPIOA->MODER &= ~(3U << (0 * 2));
    GPIOA->MODER |= (1U << (0 * 2));
}
void DHT11_Pin_Input(void) {
    GPIOA->MODER &= ~(3U << (0 * 2));
}
void DHT11_Pin_Write(uint8_t state) {
    if(state) GPIOA->BSRR = (1U << 0);
    else GPIOA->BSRR = (1U << (0 + 16));
}
uint8_t DHT11_Pin_Read(void) {
    return (GPIOA->IDR & (1U << 0)) ? 1 : 0;
}

// --- On-board LED Control ---
void Temp_LED_On(void) {
    GPIOC->BSRR = (1U << (13 + 16)); // PC13 is Active LOW
}
void Temp_LED_Off(void) {
    GPIOC->BSRR = (1U << 13);
}
void Temp_LED_Toggle(void) {
    GPIOC->ODR ^= (1U << 13);
}

// --- DHT11 Communication Functions ---
uint8_t DHT11_Start(void) {
    DHT11_Pin_Output();
    DHT11_Pin_Write(0);
    delay_ms(18);
    DHT11_Pin_Write(1);
    delay_us(30);
    DHT11_Pin_Input();

    uint32_t timeout = 100;
    while(DHT11_Pin_Read() && timeout--) delay_us(1);
    if(timeout == 0) return 0;

    timeout = 100;
    while(!DHT11_Pin_Read() && timeout--) delay_us(1);
    if(timeout == 0) return 0;
    
    timeout = 100;
    while(DHT11_Pin_Read() && timeout--) delay_us(1);
    if(timeout == 0) return 0;

    return 1;
}

uint8_t DHT11_Read_Byte(void) {
    uint8_t i, byte = 0;
    for(i = 0; i < 8; i++) {
        uint32_t timeout = 100;
        while(!DHT11_Pin_Read() && timeout--) delay_us(1);
        
        delay_us(40);
        
        if(DHT11_Pin_Read()) {
            byte |= (1 << (7 - i));
        }
        
        timeout = 100;
        while(DHT11_Pin_Read() && timeout--) delay_us(1);
    }
    return byte;
}

// *** CORRECTED FUNCTION FOR DHT22 SENSOR ***
// Replaces the old DHT11_Read_Data function.
uint8_t DHT11_Read_Data(void) {
    uint16_t raw_humidity, raw_temperature;

    // The start and byte-reading sequence is the same for DHT11 and DHT22
    if(!DHT11_Start()) {
        return 0; // Failed to start communication
    }

    dht11_data[0] = DHT11_Read_Byte(); // Humidity MSB (Most Significant Byte)
    dht11_data[1] = DHT11_Read_Byte(); // Humidity LSB (Least Significant Byte)
    dht11_data[2] = DHT11_Read_Byte(); // Temperature MSB
    dht11_data[3] = DHT11_Read_Byte(); // Temperature LSB
    dht11_data[4] = DHT11_Read_Byte(); // Checksum

    // Verify the checksum
    uint8_t checksum = dht11_data[0] + dht11_data[1] + dht11_data[2] + dht11_data[3];
    if (checksum != dht11_data[4]) {
        return 0; // Checksum error
    }

    // --- DHT22 Data Interpretation Logic ---

    // Combine the two bytes for humidity into a 16-bit value
    raw_humidity = (dht11_data[0] << 8) | dht11_data[1];
    
    // Combine the two bytes for temperature into a 16-bit value
    raw_temperature = (dht11_data[2] << 8) | dht11_data[3];

    // For DHT22, the actual value is the raw value divided by 10
    hum_int = raw_humidity / 10;
    hum_dec = raw_humidity % 10;

    // Handle temperature, including negative values
    // The highest bit (bit 15) is the sign bit for temperature
    if (raw_temperature & 0x8000) {
        // It's a negative temperature
        raw_temperature &= 0x7FFF; // Remove the sign bit
        temp_int = -(raw_temperature / 10);
        temp_dec = raw_temperature % 10;
    } else {
        // It's a positive temperature
        temp_int = raw_temperature / 10;
        temp_dec = raw_temperature % 10;
    }

    return 1; // Success
}
// --- I2C and LCD Functions ---
// ... (These functions are unchanged) ...
void I2C1_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    GPIOB->MODER &= ~((3U << 12) | (3U << 14));
    GPIOB->MODER |= ((2U << 12) | (2U << 14));
    GPIOB->OTYPER |= (1U << 6) | (1U << 7);
    GPIOB->OSPEEDR |= (3U << 12) | (3U << 14);
    GPIOB->PUPDR |= (1U << 12) | (1U << 14);
    GPIOB->AFR[0] |= (4 << 24) | (4 << 28);
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;
    I2C1->CR2 = 42;
    I2C1->CCR = 210;
    I2C1->TRISE = 43;
    I2C1->CR1 |= I2C_CR1_PE;
}

void I2C1_Write(uint8_t addr, uint8_t data) {
    while(I2C1->SR2 & I2C_SR2_BUSY);
    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));
    I2C1->DR = addr;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));
    (void)I2C1->SR2;
    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = data;
    while(!(I2C1->SR1 & I2C_SR1_BTF));
    I2C1->CR1 |= I2C_CR1_STOP;
}

void LCD_Write(uint8_t data, uint8_t rs) {
    uint8_t high_nibble = data & 0xF0;
    uint8_t low_nibble = (data << 4) & 0xF0;
    uint8_t backlight = 0x08;
    uint8_t rs_pin = rs ? 0x01 : 0x00;
    uint8_t en_high = 0x04;
    uint8_t en_low = 0x00;
    I2C1_Write(PCF8574_ADDR, high_nibble | rs_pin | backlight | en_high);
    delay_us(50);
    I2C1_Write(PCF8574_ADDR, high_nibble | rs_pin | backlight | en_low);
    delay_us(50);
    I2C1_Write(PCF8574_ADDR, low_nibble | rs_pin | backlight | en_high);
    delay_us(50);
    I2C1_Write(PCF8574_ADDR, low_nibble | rs_pin | backlight | en_low);
    delay_ms(2);
}

void LCD_SendCmd(uint8_t cmd) { LCD_Write(cmd, 0); }
void LCD_SendData(uint8_t data) { LCD_Write(data, 1); }
void LCD_Init(void) {
    delay_ms(50);
    LCD_SendCmd(0x30); delay_ms(5);
    LCD_SendCmd(0x30); delay_ms(1);
    LCD_SendCmd(0x30); delay_ms(1);
    LCD_SendCmd(0x20); delay_ms(1);
    LCD_SendCmd(0x28);
    LCD_SendCmd(0x0C);
    LCD_SendCmd(0x06);
    LCD_SendCmd(0x01);
    delay_ms(5);
}
void LCD_SetCursor(uint8_t row, uint8_t col) {
    uint8_t addr = (row == 0) ? (0x80 + col) : (0xC0 + col);
    LCD_SendCmd(addr);
}
void LCD_Print(char *str) {
    while(*str) {
        LCD_SendData(*str++);
    }
}
void USART2_Init(void) {
    // Enable GPIOA clock
    RCC->AHB1ENR |= (1 << 0);

    // PA2 (TX) to AF7
    GPIOA->MODER &= ~(3 << (2 * 2)); 
    GPIOA->MODER |=  (2 << (2 * 2));   // AF mode
    GPIOA->AFR[0] &= ~(0xF << (4 * 2));
    GPIOA->AFR[0] |=  (7 << (4 * 2));  // AF7 = USART2_TX

    // NOTE: PA3 (RX) is NOT used

    // Enable USART2 clock
    RCC->APB1ENR |= (1 << 17);

    // Oversampling by 16
    USART2->CR1 &= ~USART_CR1_OVER8;

    // Baud = 115200 @ 42 MHz
    USART2->BRR = 0x016D;

    // Enable TX only
    USART2->CR1 |= USART_CR1_TE;

    // Enable USART
    USART2->CR1 |= USART_CR1_UE;
}

void USART2_SendString(const char* str) {
    while (*str) {
        while (!(USART2->SR & USART_SR_TXE)); // wait for TX buffer empty
        USART2->DR = *str;
        str++;
    }
    while (!(USART2->SR & USART_SR_TC)); // wait for full transmission
}
// --- NVIC Interrupt Handler for Humidity Fail ---
void EXTI0_IRQHandler(void) {
    // Stop all outputs
    Temp_LED_Off();
    GPIOA->BSRR = (1U << (9 + 16));  // PA9 OFF
    GPIOA->BSRR = (1U << (10 + 16)); // PA10 OFF

    // Show LCD message
    LCD_SendCmd(0x01);
    LCD_SetCursor(0, 0);
    LCD_Print("STOPPING DUE TO");
    LCD_SetCursor(1, 0);
    LCD_Print("HUMIDITY TOO LOW");

    while (1); // freeze system
}


// --- Main Application ---
int main(void) {
    SystemClock_Config();
		
    DWT_Init();
    GPIO_Init(); // This must configure PA2 and PA3 for AF7
    I2C1_Init();
    ADC1_Init();
    USART2_Init();      // Initialize USART peripheral
    NVIC_EnableIRQ(EXTI0_IRQn);
    LCD_Init();

    // Initialize outputs to a known state
    Temp_LED_Off();
    GPIOA->BSRR = (1U << (9 + 16));  // Set PA9 LOW
    GPIOA->BSRR = (1U << (10 + 16)); // Set PA10 LOW
    delay_ms(500);

    // Startup sequence on PC13
    for(uint8_t i = 0; i < 5; i++) {
        Temp_LED_Toggle();
        delay_ms(100);
    }
    Temp_LED_Off();
    delay_ms(1000);

    LCD_SetCursor(0, 0);
    LCD_Print("System Ready!");
    delay_ms(2000);

    char temp_str[17];
    char hum_ldr_str[17];
    volatile int usart_alert_sent = 0; // Flag to send alert only once

    while(1) {
        sensor_status = DHT11_Read_Data();
        ldr_value = ADC1_Read();

        LCD_SendCmd(0x01);
        LCD_SetCursor(0, 0);

        if(sensor_status) {
						if ((hum_int >= HUM_THRESHOLD)) {
								// Trigger EXTI0 interrupt via NVIC software interrupt
								NVIC->STIR = EXTI0_IRQn;
						}
            sprintf(temp_str, "Temp: %d.%d C", temp_int, temp_dec);
            sprintf(hum_ldr_str, "H:%d%% LDR:%04u", hum_int, ldr_value);

            LCD_Print(temp_str);
            LCD_SetCursor(1, 0);
            LCD_Print(hum_ldr_str);
						
            // Temperature threshold logic
            if(temp_int >= TEMP_THRESHOLD) {
                Temp_LED_On();
                GPIOA->BSRR = (1U << 9); // Set PA9 HIGH

                // Send USART alert only once when threshold is first crossed
                if (!usart_alert_sent) {
                    USART2_SendString("ALERT: Temperature HIGH!");
                    usart_alert_sent = 1; // Mark that alert has been sent
                }
            } else {
                Temp_LED_Off();
                GPIOA->BSRR = (1U << (9 + 16));  // Set PA9 LOW
                GPIOA->BSRR = (1U << 10);      // Set PA10 HIGH (due to low temp)

                usart_alert_sent = 0; // Reset flag when temp is normal
            }

        } else {
            LCD_Print("DHT11 Error!");
            for(uint8_t i = 0; i < 6; i++) {
                Temp_LED_Toggle();
                delay_ms(100);
            }
            Temp_LED_Off();
        }

        // Independent LDR logic from your original code
        if(ldr_value < LDR_THRESHOLD){
            GPIOA->BSRR = (1U << 10); // Set PA10 HIGH (turn ON)
        } else {
            // Bit 26 sets the reset bit for pin 10 (10+16)
            GPIOA->BSRR = (1U << 26); // Set PA10 LOW (turn OFF)
        }

        delay_ms(1000);
    }
}