#include "board/sys/sys.h"

// WARNING: To stay in compliance with the SIL2 rules laid out in STM UM2331, we should never use any of the available hardware low power modes during safety function execution.
// See rule: CoU_3

// Low power state "stop mode" is only entered from SAFETY_SILENT when no safety function is active and exited via reset which is a safe state.

bool power_save_enabled = false;
#ifdef ALLOW_DEBUG
volatile bool stop_mode_requested = false;
#endif

void enable_can_transceivers(bool enabled) {
  // Leave main CAN always on for CAN-based ignition detection
  uint8_t main_bus = (harness.status == HARNESS_STATUS_FLIPPED) ? 3U : 1U;
  for(uint8_t i=1U; i<=4U; i++){
    current_board->enable_can_transceiver(i, (i == main_bus) || enabled);
  }
}

void set_power_save_state(bool enable) {
  if (enable != power_save_enabled) {
    if (enable) {
      print("enable power savings\n");

      // Disable CAN interrupts
      if (harness.status == HARNESS_STATUS_FLIPPED) {
        llcan_irq_disable(cans[0]);
      } else {
        llcan_irq_disable(cans[2]);
      }
      llcan_irq_disable(cans[1]);
    } else {
      print("disable power savings\n");

      if (harness.status == HARNESS_STATUS_FLIPPED) {
        llcan_irq_enable(cans[0]);
      } else {
        llcan_irq_enable(cans[2]);
      }
      llcan_irq_enable(cans[1]);
    }

    enable_can_transceivers(!enable);

    // Switch off IR when in power saving
    if(enable){
      current_board->set_ir_power(0U);
    }

    power_save_enabled = enable;
  }
}

static void enter_stop_mode(void) {
  // SBU pins to input for ignition check below
  set_gpio_mode(current_board->harness_config->GPIO_SBU1,
                current_board->harness_config->pin_SBU1, MODE_INPUT);
  set_gpio_mode(current_board->harness_config->GPIO_SBU2,
                current_board->harness_config->pin_SBU2, MODE_INPUT);

  // reset if ignition just came on before going to sleep
  if (harness_check_ignition()) {
    NVIC_SystemReset();
  }

  // standby mode - wakeup via WKUP pins or NRST
  register_set_bits(&(PWR->CPUCR), PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3);

  // WKUP pins for standby wakeup
  // WKUP1(PA0): IGN      — rising edge (off - on), pull-down
  // WKUP2(PA2): CAN0 RX  — falling edge (recessive - dominant), pull-up
  // WKUP4(PC13): CAN1 RX — falling edge, pull-up
  // WKUP6(PC1): CAN2 RX  — falling edge, pull-up
  PWR->WKUPCR = PWR_WKUPCR_WKUPC1 | PWR_WKUPCR_WKUPC2 | PWR_WKUPCR_WKUPC4 | PWR_WKUPCR_WKUPC6;
  PWR->WKUPEPR = PWR_WKUPEPR_WKUPEN1 | PWR_WKUPEPR_WKUPEN2 | PWR_WKUPEPR_WKUPEN4 | PWR_WKUPEPR_WKUPEN6 |
                 PWR_WKUPEPR_WKUPP2 | PWR_WKUPEPR_WKUPP4 | PWR_WKUPEPR_WKUPP6 |
                 PWR_WKUPEPR_WKUPPUPD1_1 |
                 PWR_WKUPEPR_WKUPPUPD2_0 | PWR_WKUPEPR_WKUPPUPD4_0 | PWR_WKUPEPR_WKUPPUPD6_0;

  // enter standby on WFI
  SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

  __disable_irq();

  // disable all NVIC interrupts and clear pending
  for (uint32_t i = 0U; i < 8U; i++) {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }

  __DSB();
  __ISB();
  __WFI();

  NVIC_SystemReset();
}
