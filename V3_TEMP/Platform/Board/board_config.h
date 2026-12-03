#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/*
 * Square V1 board profile, schematic dated 2026-11-20.
 * Intended destination: Platform/Board/board_config.h.
 * Hardware routing is owned by STSPIN32G4.ioc; Board_Configure applies
 * the timing and PGA configuration while PWM and ADCs are disabled.
 * This profile targets the square board, not the previous vendor board.
 *
 * STSPIN32G4: 24 MHz HSE -> 170 MHz MCU/timers, ADC12 asynchronous clock: PLLP 48.571 MHz, DIV1.
 * Internal PWM, gate I2C, READY and nFAULT connections remain unchanged.
 * CubeMX/Platform routing:
 *   U current: PB0 -> OPAMP3 VINP0, PB2 -> VINM0/GND -> ADC2 IN18
 *   V current: PA7 -> OPAMP2 VINP0, PA5 -> VINM0/GND -> ADC2 IN16
 *   W current: PA1 -> OPAMP1 VINP0, PA3 -> VINM0/GND -> ADC1 IN13
 *   All OPAMPs: PGA differential +16/-15, internal output, high-speed mode.
 *   Vbus: PA0 / ADC1 IN1. Reassemble current frames in U,V,W order.
 *   SPI1: PB3 SCK, PB4 MISO, PB5 MOSI, PB6 software CS.
 *   USART1: PA9 TX, PA10 RX. FDCAN1: PA12 TX, PA11 RX.
 *   Status LED: PC13 active-low. Key: PB7 active-low. SWD: PA13/PA14.
 * Encoder CS and LED names are generated GPIO labels consumed by the drivers.
 */
#define BOARD_ADC_REFERENCE_V 3.3f
#define BOARD_CURRENT_PGA_GAIN 16.0f
#define BOARD_BOOTSTRAP_MS 10u
#define BOARD_OUTPUT_SETTLE_MS 1u
#ifndef BOARD_PWM_FREQUENCY_HZ
#define BOARD_PWM_FREQUENCY_HZ 30000u
#endif
#define BOARD_PWM_MIN_HZ 10000u
#define BOARD_PWM_MAX_HZ 60000u
#if BOARD_PWM_FREQUENCY_HZ < BOARD_PWM_MIN_HZ || BOARD_PWM_FREQUENCY_HZ > BOARD_PWM_MAX_HZ
#error "PWM frequency must be within the 10 to 60 kHz board profile"
#endif
/* Use the common rank-1 U/W aperture for the regulator. All three raw
 * channels still take part in ADC and overcurrent protection. */
#ifndef BOARD_RECONSTRUCT_V
#define BOARD_RECONSTRUCT_V 0
#endif
/* Qualification build: pick the synchronous pair from the active PWM duties. */
#ifndef BOARD_SELECT_CURRENT_PAIR
#define BOARD_SELECT_CURRENT_PAIR 1
#endif
#ifdef SWEEP_CENTERED_CURRENT
#if !defined(CURRENT_SWEEP) || !BOARD_SELECT_CURRENT_PAIR || defined(CURRENT_SWEEP_UV_PAIR)
#error "Centered current sampling requires the three-shunt sweep profile"
#endif
/* Static injected contexts: ADC1 W,W and ADC2 U,V,U. In both sequences
 * rank 2 has the same aperture. ADC2 finishes last and owns the frame IRQ. */
#define BOARD_CENTERED_ADC1_RANKS (1u | (13u<<ADC_JSQR_JSQ1_Pos) | (13u<<ADC_JSQR_JSQ2_Pos))
#define BOARD_CENTERED_ADC2_RANKS (2u | (18u<<ADC_JSQR_JSQ1_Pos) | (16u<<ADC_JSQR_JSQ2_Pos) | (18u<<ADC_JSQR_JSQ3_Pos))
#endif
#if BOARD_SELECT_CURRENT_PAIR && (BOARD_RECONSTRUCT_V || defined(ADC_V_FIRST_TEST) || \
    defined(ADC_OFF_PAD_TEST) || defined(ADC_V_PAD_OBSERVE) || defined(ADC_V_REPEAT_TEST) || \
    defined(ADC_OFF_U_PAIR_TEST) || defined(SHUNT_PROBE_PHASE))
#error "Adaptive current pairing requires the standard two injected ranks"
#endif
#if BOARD_RECONSTRUCT_V && defined(ADC_V_FIRST_TEST)
#error "Reconstructing V requires U and W on the first injected rank"
#endif
/* Desired control rate. The board schedules an integer number of full carriers
 * per update, with a separate carrier for the phase-voltage profiler. */
/* Update at TIM1 overflow. The quiet interval then spans the preload latch. */
#ifndef BOARD_CREST_UPDATE
#define BOARD_CREST_UPDATE 0
#endif
#ifndef BOARD_CONTROL_TARGET_HZ
#define BOARD_CONTROL_TARGET_HZ 20000u
#endif
#define BOARD_CONTROL_MAX_HZ 20000u
/* 0 selects the commissioned rolling grid. 4 explicitly selects four
 * quadrants per carrier. Reject infeasible requests for the selected grid. */
#ifndef BOARD_TERMINAL_VOLTAGE_GRID
#define BOARD_TERMINAL_VOLTAGE_GRID 0u
#endif
/* Regular voltage scans per control frame, in rolling mode only.
 * 0 keeps automatic sizing. Positive counts must yield at least four
 * distinct carrier phases and fit the ADC and PWM timing constraints. */
#ifndef BOARD_TERMINAL_ROLLING_SCANS
#define BOARD_TERMINAL_ROLLING_SCANS 5u
#endif
/* Includes the latency from physical JEOS until the ADC handler starts. */
#define BOARD_CONTROL_BUDGET_US 27.0f
#define BOARD_COMMIT_GUARD_US 1.0f
/* Initial bring-up values; MOS switching times require this board's waveform. */
#define BOARD_DEADTIME_NS 1000u
#define BOARD_CURRENT_TRISE_NS 1000u
#define BOARD_CURRENT_TNOISE_NS 100u
#ifndef BOARD_SAMPLING_SETTLE_US
#define BOARD_SAMPLING_SETTLE_US 7.0f
#endif
#ifdef ADC_LONG_HOLD_TEST
#define BOARD_CURRENT_ADC_CYCLES 47.5f
#elif !defined(BOARD_CURRENT_ADC_CYCLES)
#define BOARD_CURRENT_ADC_CYCLES 24.5f /* 504 ns at PLLP /7 for internal OPAMP. */
#endif
/* ADC injected conversions per current rank. Use 1 for a raw sample. */
#ifndef BOARD_CURRENT_OVERSAMPLING
#define BOARD_CURRENT_OVERSAMPLING 2u
#endif
#if BOARD_CURRENT_OVERSAMPLING != 1u && BOARD_CURRENT_OVERSAMPLING != 2u && BOARD_CURRENT_OVERSAMPLING != 4u
#error "BOARD_CURRENT_OVERSAMPLING must be 1, 2 or 4"
#endif
#ifdef SHUNT_PROBE_PHASE
#if !defined(CURRENT_BANDWIDTH_TEST) || (SHUNT_PROBE_PHASE != 1 && SHUNT_PROBE_PHASE != 2) || defined(ADC_V_FIRST_TEST) || defined(ADC_V_PAD_OBSERVE) || defined(ADC_OFF_PAD_TEST) || defined(ADC_V_REPEAT_TEST)
#error "Choose early U (1) or V (2) for the fixed-field probe with standard U/V control ranks"
#endif
/* One early current rank and a padding rank before the ordinary control pair. */
#define SHUNT_PROBE_PAD_CYCLES 92.5f
#define SHUNT_PROBE_PREFIX_CYCLES (BOARD_CURRENT_ADC_CYCLES+12.5f+SHUNT_PROBE_PAD_CYCLES+12.5f)
#endif
#define BOARD_VBUS_ADC_CYCLES 47.5f
/* PC2/PC1/PC0 terminal voltage dividers, ordered U/V/W. */
#define BOARD_TERMINAL_TOP_OHM 47000.0f
#define BOARD_TERMINAL_BOTTOM_OHM 4700.0f
#define BOARD_TERMINAL_FILTER_F 10e-9f
#define BOARD_TERMINAL_ADC_CYCLES 12.5f
#define BOARD_GATE_VCC_V 12u
/* Flying precharge: C11/C12/C13 are 330 nF. Reserve 6.5 V at BOOTx-OUTx
 * and 1.0 V for diode/headroom, from the worst-case buck voltage. */
#define BOARD_FLY_BOOTSTRAP_US 600u
#define BOARD_FLY_BOOTSTRAP_SPAN_V (0.9f*BOARD_GATE_VCC_V-7.5f)
#ifdef SIX_STEP_JOG
#define BOARD_GATE_VDS_DEGLITCH_US 2u /* Short high-side pulses at 10 kHz. */
#else
#define BOARD_GATE_VDS_DEGLITCH_US 6u
#endif
#define BOARD_GATE_VCC_BITS (BOARD_GATE_VCC_V==15u?3u:(BOARD_GATE_VCC_V-8u)/2u)
#define BOARD_GATE_LOGIC_BITS (0x73u | (BOARD_GATE_VDS_DEGLITCH_US==4u?4u:BOARD_GATE_VDS_DEGLITCH_US==3u?8u:BOARD_GATE_VDS_DEGLITCH_US==2u?12u:0u))
/* R52 / R53 / C36; gain 16, Thevenin resistance 9375 ohm, tau 0.9375 ms. */
#define BOARD_VBUS_TOP_OHM 150000.0f
#define BOARD_VBUS_BOTTOM_OHM 10000.0f
#define BOARD_VBUS_FILTER_F 100e-9f
/* Existing MT6701 protocol profile; the schematic specifies only its connector. */
#define BOARD_ENCODER_COUNTS 16384u
#define BOARD_ENCODER_CRC_INITIAL 0u
#define BOARD_AUX_ENABLED 0
#define BOARD_AUX_ADDRESS_7BIT 0x06u
#define BOARD_AUX_PERIOD_MS 10u
#define BOARD_TIMER_HZ 170000000u
#define BOARD_ADC_HZ (340000000u/7u)
#define BOARD_ENCODER_TIMEOUT_TICKS (BOARD_TIMER_HZ/2000u)
#endif
