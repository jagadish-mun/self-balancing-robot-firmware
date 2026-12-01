#include "platform/stm32f411/board.hpp"

#include <cmath>
#include <limits>

#include "stm32f4xx.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_ll_pwr.h"
#include "stm32f4xx_ll_rcc.h"
#include "stm32f4xx_ll_system.h"

namespace board {

namespace {

// Every wait in init code is bounded; a stuck peripheral returns false instead of hanging.
template <class Cond>
bool wait_for(Cond cond, uint32_t max_iterations) {
  for (uint32_t i = 0; i < max_iterations; ++i) {
    if (cond()) return true;
  }
  return false;
}

constexpr uint32_t kMotorPinsA = LL_GPIO_PIN_8 | LL_GPIO_PIN_9 | LL_GPIO_PIN_10;  // PWMA PWMB STBY
constexpr uint32_t kMotorPinsB =
    LL_GPIO_PIN_12 | LL_GPIO_PIN_13 | LL_GPIO_PIN_14 | LL_GPIO_PIN_15;  // AIN1/2 BIN1/2

// Drive the pins low FIRST, then make them outputs, so they never glitch high.
void outputs_low(GPIO_TypeDef* port, uint32_t pins) {
  port->BSRR = pins << 16u;
  for (uint32_t bit = 0; bit < 16u; ++bit) {
    const uint32_t pin = 1u << bit;
    if ((pins & pin) != 0u) {
      LL_GPIO_SetPinOutputType(port, pin, LL_GPIO_OUTPUT_PUSHPULL);
      LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_OUTPUT);
    }
  }
}

void af_pin(GPIO_TypeDef* port, uint32_t pin, uint32_t af, uint32_t pull) {
  LL_GPIO_SetPinSpeed(port, pin, LL_GPIO_SPEED_FREQ_HIGH);
  LL_GPIO_SetPinPull(port, pin, pull);
  if (pin <= LL_GPIO_PIN_7) {
    LL_GPIO_SetAFPin_0_7(port, pin, af);
  } else {
    LL_GPIO_SetAFPin_8_15(port, pin, af);
  }
  LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_ALTERNATE);
}

void encoder_timer(TIM_TypeDef* tim) {
  tim->PSC = 0;
  tim->ARR = 0xFFFFu;
  tim->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;  // encoder mode 3: count both edges of A and B
  // CC1/CC2 as inputs on TI1/TI2, digital filter N=8 against motor noise.
  tim->CCMR1 =
      TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (3u << TIM_CCMR1_IC1F_Pos) | (3u << TIM_CCMR1_IC2F_Pos);
  tim->CCER = 0;  // non-inverted; wheel direction sign lives in config::kEncoderDir*
  tim->CNT = 0;
  tim->CR1 = TIM_CR1_CEN;
}

}  // namespace

void motors_safe_early() {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
  (void)RCC->AHB1ENR;  // read back: the clock must be on before the GPIO writes
  outputs_low(GPIOA, kMotorPinsA);
  outputs_low(GPIOB, kMotorPinsB);
}

void motors_off_raw() {
  TIM1->BDTR &= ~TIM_BDTR_MOE;       // PWM outputs off
  GPIOA->BSRR = kMotorPinsA << 16u;  // STBY low, PWM pins low
  GPIOB->BSRR = kMotorPinsB << 16u;  // all direction inputs low
  // PWM pins back to plain GPIO outputs (driven low above).
  GPIOA->MODER = (GPIOA->MODER & ~(GPIO_MODER_MODER8 | GPIO_MODER_MODER9)) | GPIO_MODER_MODER8_0 |
                 GPIO_MODER_MODER9_0;
}

ClockSource clock_init() {
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_3);  // 3 wait states for 90-100 MHz at 2.7-3.6 V
  wait_for([] { return LL_FLASH_GetLatency() == LL_FLASH_LATENCY_3; }, 1000);
  FLASH->ACR |= FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
  LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);

  LL_RCC_HSE_Enable();
  const bool hse = wait_for([] { return LL_RCC_HSE_IsReady() != 0u; }, 200'000);
  // 25 MHz HSE / 25 or 16 MHz HSI / 16 = 1 MHz -> x200 = 200 MHz VCO -> /2 = 100 MHz SYSCLK.
  const uint32_t src = hse ? LL_RCC_PLLSOURCE_HSE : LL_RCC_PLLSOURCE_HSI;
  const uint32_t pllm = hse ? LL_RCC_PLLM_DIV_25 : LL_RCC_PLLM_DIV_16;
  LL_RCC_PLL_ConfigDomain_SYS(src, pllm, 200, LL_RCC_PLLP_DIV_2);
  LL_RCC_PLL_ConfigDomain_48M(src, pllm, 200, LL_RCC_PLLQ_DIV_5);  // 40 MHz, unused (no USB)
  LL_RCC_PLL_Enable();
  if (!wait_for([] { return LL_RCC_PLL_IsReady() != 0u; }, 200'000)) {
    return ClockSource::kFailed;  // still on HSI 16 MHz: main() never starts the control loop
  }
  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_2);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
  if (!wait_for([] { return LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PLL; },
                200'000)) {
    return ClockSource::kFailed;
  }
  SystemCoreClock = kSysClkHz;
  return hse ? ClockSource::kHse : ClockSource::kHsi;
}

void dwt_init() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void timebase_init() {
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
  (void)RCC->APB1ENR;
  // APB1 prescaler is 2, so the timer clock is 2 x 50 MHz = 100 MHz.
  TIM2->PSC = kSysClkHz / kTimebaseHz - 1u;
  TIM2->ARR = 0xFFFFFFFFu;
  TIM2->EGR = TIM_EGR_UG;  // load the prescaler now
  TIM2->SR = 0;
  TIM2->CCMR1 = 0;  // CC1 output compare, frozen: used only as an interrupt source
  TIM2->CR1 = TIM_CR1_CEN;
  NVIC_SetPriority(TIM2_IRQn, 0);
}

void control_tick_start() {
  TIM2->CCR1 = TIM2->CNT + kControlPeriodTicks;
  TIM2->SR = ~TIM_SR_CC1IF;
  TIM2->DIER |= TIM_DIER_CC1IE;
  NVIC_EnableIRQ(TIM2_IRQn);
}

void pwm_init() {
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  (void)RCC->APB2ENR;
  TIM1->PSC = 0;                       // 100 MHz
  TIM1->ARR = config::kPwmSteps - 1u;  // 20 kHz, 5000 steps
  TIM1->CCR1 = 0;
  TIM1->CCR2 = 0;
  TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC2M_Pos) |
                TIM_CCMR1_OC2PE;  // PWM mode 1, preloaded
  TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->BDTR = TIM_BDTR_MOE;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
  // Only now hand PA8/PA9 to the timer: its outputs are already at 0 % duty.
  af_pin(GPIOA, LL_GPIO_PIN_8, LL_GPIO_AF_1, LL_GPIO_PULL_NO);
  af_pin(GPIOA, LL_GPIO_PIN_9, LL_GPIO_AF_1, LL_GPIO_PULL_NO);
  // STBY stays low here; Stm32Hal::Motor raises it only while a motor is being driven.
}

void encoders_init() {
  RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
  (void)RCC->APB1ENR;
  af_pin(GPIOA, LL_GPIO_PIN_6, LL_GPIO_AF_2, LL_GPIO_PULL_UP);
  af_pin(GPIOA, LL_GPIO_PIN_7, LL_GPIO_AF_2, LL_GPIO_PULL_UP);
  af_pin(GPIOB, LL_GPIO_PIN_6, LL_GPIO_AF_2, LL_GPIO_PULL_UP);
  af_pin(GPIOB, LL_GPIO_PIN_7, LL_GPIO_AF_2, LL_GPIO_PULL_UP);
  encoder_timer(TIM3);
  encoder_timer(TIM4);
}

void adc_init() {
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  (void)RCC->APB2ENR;
  LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_4, LL_GPIO_MODE_ANALOG);
  ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;  // 100 MHz / 4 = 25 MHz
  ADC1->SMPR2 = 7u << ADC_SMPR2_SMP4_Pos;                      // 480 cycles: high-impedance divider
  ADC1->SQR1 = 0;                                              // one conversion
  ADC1->SQR3 = 4u;                                             // channel 4 (PA4)
  ADC1->CR2 = ADC_CR2_ADON;
  wait_for([] { return false; }, 1000);  // ~tens of us for the ADC to stabilise
}

float battery_read_v() {
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  if (!wait_for([] { return (ADC1->SR & ADC_SR_EOC) != 0u; }, 10'000)) {
    return std::numeric_limits<float>::quiet_NaN();  // treated as low battery: fails safe
  }
  const auto raw = static_cast<float>(ADC1->DR & 0xFFFu);
  return raw / 4095.0f * kAdcVref_v * kBatteryDividerRatio;
}

void iwdg_start() {
  // LSI ~32 kHz (17-47 kHz over process/temperature) / 4 = 8 kHz; reload 160 -> ~20 ms nominal.
  IWDG->KR = 0x5555u;  // unlock PR/RLR
  IWDG->PR = 0;
  IWDG->RLR = 160u;
  wait_for([] { return IWDG->SR == 0u; }, 100'000);
  IWDG->KR = 0xAAAAu;  // reload
  IWDG->KR = 0xCCCCu;  // start (also starts the LSI)
}

void led_init() {
  GPIOC->BSRR = LL_GPIO_PIN_13;  // active low: start off
  LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_13, LL_GPIO_MODE_OUTPUT);
}

void led_set(bool on) { GPIOC->BSRR = on ? (LL_GPIO_PIN_13 << 16u) : LL_GPIO_PIN_13; }

}  // namespace board
