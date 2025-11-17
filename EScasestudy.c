#include "stm32f4xx.h"
int adcData;
const int threshold=1024;
volatile int ledControlledByInterrupt=0;
volatile int sysTickOverride=0;
void SysTick_Init(void){
    SysTick->LOAD=160000-1;
    SysTick->VAL=0;
    SysTick->CTRL=7;
}
void SysTick_Handler(void){
    if(sysTickOverride){
        GPIOC->ODR ^= (1U<<13);
    }else{
        GPIOC->ODR &= ~(1U<<13);
    }
}
int main(void){
    RCC->AHB1ENR |= (1U<<0);
    RCC->AHB1ENR |= (1U<<1);
    RCC->AHB1ENR |= (1U<<2);
    RCC->APB2ENR |= (1U<<8);
    RCC->APB2ENR |= (1U<<14);

    GPIOC->MODER &= ~(0x3 << 28);
    GPIOC->MODER |= (0x1<<28);

    GPIOC->MODER &= ~(0x3<<26);
    GPIOC->MODER |= (0x1<<26);

    GPIOA->MODER &= ~(0x3<<0); //PA0 input
    GPIOA->PUPDR &= ~(0x3<<0);
    GPIOA->PUPDR |= (0x1<<0);

    GPIOA->MODER &= ~(0x3 << 12);  //PA6 input
    GPIOA->PUPDR &= ~(0x3 << 12);
    GPIOA->PUPDR |= (0x1 << 12);

    GPIOB->MODER &= ~(0x3 << 20); //PB10
    GPIOB->PUPDR &= ~(0x3 << 20);
    GPIOB->PUPDR |= (0x1 << 20);

    GPIOA->MODER &= ~(0x3 << 2);

    ADC->CCR=0;
    ADC1->SMPR2=0;
    ADC1->CR1=0;
    ADC1->CR2=0;
    ADC1->SQR3=1;
    ADC1->SQR1=0;
    ADC1->CR2 |= (1U<<1);
    ADC1->CR2 |= 1;
    while((ADC1->CR2 & 1 )==0 ){}
    ADC1->CR2 |= (1U<<30);

    SYSCFG->EXTICR[1] &= ~(0xF <<8);
    SYSCFG->EXTICR[1] |= (0x0 <<8);
    SYSCFG->EXTICR[2] &= ~(0xF <<8);
    SYSCFG->EXTICR[2] |= (0x1 <<8);

    EXTI->IMR |= (1<<6);
    EXTI->IMR |= (1<<10);
    EXTI->FTSR |= (1<<6);
    EXTI->FTSR |= (1<<10);
    
    __disable_irq();
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    __enable_irq();

    SysTick_Init();

    while(1){
        if(!(GPIOA->IDR & (1<<0))){
            sysTickOverride=1;
        }else{
            sysTickOverride=0;
        }
        if(!sysTickOverride){
            while(!(ADC1->SR & (1<<1))){}
            adcData=ADC1->DR;
        if(!ledControlledByInterrupt){
            if(adcData>threshold){
                GPIOC->ODR |= (1U<<14);
            }
            else{
                GPIOC->ODR &= ~(1U<<14);
            }
          }
            
        }
    }
}
void EXTI9_5_IRQHandler(void){
    if(EXTI->PR & (1<<6)){
        EXTI->PR |= (1<<6);
        if(!sysTickOverride){
             GPIOC->ODR |= (1 << 14); // LED ON
            ledControlledByInterrupt = 1; // Interrupt takes control
        }
    }
}
void EXTI15_10_IRQHandler(void){
    if(EXTI->PR & (1<<10)){
        EXTI->PR |= (1<<10);
        if(!sysTickOverride){
            GPIOC->ODR &= ~(1<<14);
            ledControlledByInterrupt=1;
        }
    }
}