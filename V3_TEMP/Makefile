# Hand-written build entry. CubeMX may regenerate Platform/CubeMX/Makefile freely.
# Windows: mingw32-make GCC_PATH=C:/path/to/arm-none-eabi/bin
# Use BUILD_DIR=... to keep artifacts outside the delivery source folder.
.DEFAULT_GOAL := all
# The board configuration uses the HSO supplied with the local MCSDK project.
PWM_HZ ?= $(if $(filter 1,$(SIX_STEP_JOG)),10000,30000)
CONTROL_HZ ?= $(if $(filter 1,$(ROTATING_HFI)),15000,20000)
HFI_FW_TRIAL ?= $(ROTATING_HFI)
CONTINUOUS_HFI ?= 0
M3508_BENCH ?= $(filter 1,$(M3508_WINDING) $(M3508_AXIS_PROBE))
ifeq ($(CONTINUOUS_HFI),1)
ifneq ($(ROTATING_HFI),1)
$(error CONTINUOUS_HFI requires the rotating-HFI bench profile)
endif
endif
CURRENT_PAIR ?= $(if $(filter 1,$(CURRENT_SWEEP)),0,1)
SWEEP_CENTERED_CURRENT ?= $(if $(filter 1-1,$(CURRENT_SWEEP)-$(CURRENT_PAIR)),1,0)
ROLLING_SCANS ?= 5
BOARD_24V ?= 1
ifneq ($(BOARD_24V),1)
$(error This board profile requires the 24 V board profile)
endif
ifneq ($(filter 1,$(SWD_BENCH) $(RAW_UVW_TRACE) $(MAINTENANCE)),)
$(error Use ROTATING_HFI=1 for the supported bench profile. These separate legacy targets are not packaged.)
endif
HSO_VENDOR_DIR ?= ThirdParty/hso_vendor
ifeq ($(strip $(HSO_VENDOR_DIR)),)
$(error This board profile requires the HSO library)
endif
timing_suffix = -pwm$(PWM_HZ)-ctrl$(CONTROL_HZ)-pair$(CURRENT_PAIR)-vscan$(ROLLING_SCANS)-sc$(or $(SPEED_CONTROLLER),default)$(if $(filter 1,$(CONTINUOUS_HFI)),-continuous)
BUILD_DIR ?= build-v3$(if $(filter 1,$(ROTATING_HFI)),-hfi,-formal)$(timing_suffix)$(if $(filter 1,$(IF_HSO_BASELINE_MODEL_SPEED)),-ifmodel)$(if $(filter 1,$(IF_HSO_RAMP_FF_TRIAL)),-rampff)
GCC_PATH ?=
ifneq ($(CONTROL_CURRENT_BANDWIDTH_HZ),)
timing_suffix := $(timing_suffix)-bw$(CONTROL_CURRENT_BANDWIDTH_HZ)
endif
ifeq ($(BOARD_R010),1)
timing_suffix := $(timing_suffix)-r010
endif
ifeq ($(UART_JOG),1)
ifneq ($(filter 1,$(ROTATING_HFI)),)
$(error UART_JOG uses the formal I/f + HSO profile)
endif
timing_suffix := $(timing_suffix)-uart-jog
endif
PREFIX := $(if $(GCC_PATH),$(GCC_PATH)/,)arm-none-eabi-
ifeq ($(COMMISSION_ADC),1)
ifneq ($(filter 1,$(UART_JOG) $(ROTATING_HFI) $(CURRENT_SWEEP)),)
$(error COMMISSION_ADC is an independent bridge-off measurement profile)
endif
timing_suffix := $(timing_suffix)-adc
endif
ifeq ($(CURRENT_SWEEP),1)
ifneq ($(MOTOR_3508)-$(BOARD_R010),1-1)
$(error CURRENT_SWEEP requires MOTOR_3508=1 BOARD_R010=1)
endif
ifeq ($(filter 0 1,$(CURRENT_PAIR)),)
$(error CURRENT_SWEEP requires CURRENT_PAIR=0 or CURRENT_PAIR=1)
endif
ifneq ($(filter 1,$(UART_JOG) $(ROTATING_HFI)),)
$(error CURRENT_SWEEP is a dedicated fixed-axis bench profile)
endif
timing_suffix := $(timing_suffix)-sweep
endif
ifeq ($(M3508_BENCH),1)
ifneq ($(CURRENT_SWEEP)-$(CURRENT_PAIR),1-1)
$(error M3508_BENCH requires CURRENT_SWEEP=1 CURRENT_PAIR=1)
endif
timing_suffix := $(timing_suffix)-bench
endif
ifeq ($(M3508_WINDING),1)
ifneq ($(M3508_BENCH),1)
$(error M3508_WINDING requires the M3508 bench transport)
endif
timing_suffix := $(timing_suffix)-winding
endif
ifeq ($(M3508_AXIS_PROBE),1)
ifneq ($(M3508_BENCH)-$(SWEEP_SWD)-$(SWEEP_CENTERED_CURRENT),1-1-1)
$(error M3508_AXIS_PROBE requires the centered M3508 SWD bench)
endif
ifneq ($(filter 1,$(M3508_WINDING) $(M3508_LOW_SIGNAL)),)
$(error Select the axis probe separately from winding or current-loop measurements)
endif
AXIS_PROBE_CYCLES ?= 35
AXIS_PROBE_MV ?= 120
ifneq ($(words $(AXIS_PROBE_CYCLES) $(AXIS_PROBE_MV)),2)
$(error Select one AXIS_PROBE_CYCLES value and one AXIS_PROBE_MV value)
endif
ifeq ($(filter 21 35 55,$(AXIS_PROBE_CYCLES)),)
$(error AXIS_PROBE_CYCLES must be 21, 35 or 55 cycles per half-window)
endif
ifeq ($(filter 120 180,$(AXIS_PROBE_MV)),)
$(error AXIS_PROBE_MV must be 120 or 180 mV peak)
endif
timing_suffix := $(timing_suffix)-axisprobe
ifneq ($(AXIS_PROBE_CYCLES)-$(AXIS_PROBE_MV),35-120)
timing_suffix := $(timing_suffix)-c$(AXIS_PROBE_CYCLES)-$(AXIS_PROBE_MV)mv
endif
endif
ifeq ($(M3508_INDUCTANCE),1)
ifneq ($(M3508_WINDING)-$(SWEEP_CENTERED_CURRENT),1-1)
$(error M3508_INDUCTANCE requires M3508_WINDING=1 and centered three-shunt current sampling)
endif
timing_suffix := $(timing_suffix)-inductance
endif
ifeq ($(M3508_RESISTANCE),1)
ifneq ($(M3508_WINDING)-$(SWEEP_CENTERED_CURRENT),1-1)
$(error M3508_RESISTANCE requires M3508_WINDING=1 and centered three-shunt current sampling)
endif
ifeq ($(M3508_INDUCTANCE),1)
$(error Select either M3508_RESISTANCE or M3508_INDUCTANCE for a dedicated winding measurement)
endif
timing_suffix := $(timing_suffix)-resistance-v5
endif
ifeq ($(M3508_LOW_SIGNAL),1)
ifneq ($(M3508_BENCH)-$(filter 1,$(M3508_WINDING)),1-)
$(error M3508_LOW_SIGNAL is only available for the M3508 wideband bench)
endif
timing_suffix := $(timing_suffix)-low
endif
ifeq ($(M3508_BANDWIDTH_FINE),1)
ifneq ($(M3508_LOW_SIGNAL),1)
$(error M3508_BANDWIDTH_FINE requires M3508_LOW_SIGNAL=1 on the wideband bench)
endif
timing_suffix := $(timing_suffix)-fine
endif
ifeq ($(M3508_BANDWIDTH_300),1)
ifneq ($(M3508_BANDWIDTH_FINE),1)
$(error M3508_BANDWIDTH_300 requires the low-signal fine bandwidth profile)
endif
timing_suffix := $(timing_suffix)-target300
endif
ifeq ($(M3508_PI_TUNED),1)
ifneq ($(M3508_BANDWIDTH_FINE),1)
$(error M3508_PI_TUNED requires the low-signal fine bandwidth profile)
endif
timing_suffix := $(timing_suffix)-pituned
endif
ifeq ($(M3508_ADC_AUDIT),1)
ifneq ($(M3508_PI_TUNED)-$(M3508_BANDWIDTH_300)-$(SWEEP_CENTERED_CURRENT)-$(SWEEP_SWD),1-1-1-1)
$(error M3508_ADC_AUDIT requires the centered SWD 300 Hz tuned PI bench)
endif
timing_suffix := $(timing_suffix)-adcaudit
endif
ifeq ($(SWEEP_SWD),1)
ifneq ($(M3508_BENCH),1)
$(error SWEEP_SWD requires the M3508 fixed-axis bench profile)
endif
timing_suffix := $(timing_suffix)-swd
endif
ifeq ($(SWEEP_CENTERED_CURRENT),1)
ifneq ($(CURRENT_SWEEP)-$(CURRENT_PAIR),1-1)
$(error SWEEP_CENTERED_CURRENT requires CURRENT_SWEEP=1 CURRENT_PAIR=1)
endif
timing_suffix := $(timing_suffix)-center
endif
ifeq ($(SIX_STEP_JOG),1)
ifneq ($(MOTOR_3508)-$(BOARD_R010)-$(PWM_HZ),1-1-10000)
$(error SIX_STEP_JOG requires MOTOR_3508=1 BOARD_R010=1 and 10000 Hz PWM)
endif
ifneq ($(filter 1,$(UART_JOG) $(ROTATING_HFI) $(CURRENT_SWEEP) $(COMMISSION_ADC)),)
$(error SIX_STEP_JOG is a dedicated open-loop bench profile)
endif
timing_suffix := $(timing_suffix)-six-step
endif
ifeq ($(MOTOR_3508),1)
ifneq ($(BOARD_R010),1)
$(error This 3508 board requires BOARD_R010=1)
endif
ifneq ($(filter 1,$(ROTATING_HFI)),)
$(error The existing rotating-HFI test fixture is calibrated for MN501)
endif
timing_suffix := $(timing_suffix)-3508
endif
CC := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE := $(PREFIX)size
CUBE := Platform/CubeMX
TARGET := STSPIN32G4
# The final 2 KiB page is reserved by Platform/Board/app_flash_limit.ld.
APP_FLASH_BYTES := 129024
RELEASE_FLASH_BUDGET_BYTES := 108544
MC_FUNCTIONS := MotorControl/Functions
USER_DIRS := Application Application/Config MotorControl/StateMachine \
 Platform/Board Platform/Drivers Tools/Math Tools/Electrical Tools/Control Tools/Protocol Tools/Design \
 $(MC_FUNCTIONS) $(MC_FUNCTIONS)/Startup $(MC_FUNCTIONS)/Observer/HSO \
 $(MC_FUNCTIONS)/Observer/HFI $(MC_FUNCTIONS)/Run Bench
HAL_NAMES := hal hal_rcc hal_rcc_ex hal_flash hal_flash_ex hal_flash_ramfunc \
 hal_gpio hal_dma hal_dma_ex hal_pwr hal_pwr_ex hal_cortex hal_exti \
 hal_adc hal_adc_ex hal_cordic hal_dac hal_dac_ex hal_fdcan hal_i2c hal_i2c_ex \
 hal_opamp hal_opamp_ex hal_spi hal_spi_ex hal_tim hal_tim_ex hal_uart hal_uart_ex
# Keep the V3.0 link order when source paths or basenames change.
C_SOURCES := $(wildcard Application/*.c Application/Config/*.c) \
 $(addprefix $(MC_FUNCTIONS)/,Startup/if_field.c Startup/hfi_flux_handoff.c \
  Observer/HFI/hfi_carrier.c Observer/HFI/hfi_polarity.c Observer/HSO/hso_observer.c \
  current_sensing.c Observer/HFI/rotating_hfi.c field_weakening.c \
  Observer/HFI/hfi_bias_probe.c Observer/HFI/hfi_d_axis.c foc.c protection.c \
  motor_reference.c Run/speed_controller.c Startup/hfi_startup.c) \
 $(addprefix MotorControl/StateMachine/,motor_registry.c motor_supervisor.c failure_policy.c) \
 $(wildcard Platform/Board/*.c Platform/Drivers/*.c Tools/Math/*.c Tools/Electrical/*.c) \
 $(addprefix Tools/Control/,pi_controller.c motor_command.c ladrc_speed.c sliding_speed.c pid.c phase_pll.c) \
 $(wildcard Tools/Protocol/*.c Tools/Design/*.c) \
 $(addprefix $(MC_FUNCTIONS)/,Startup/start_hfi.c Startup/start_if.c Observer/HSO/hso_module.c \
  Observer/HSO/observer_quality.c Observer/HFI/hfi_observer.c Run/motor_run.c) \
 $(if $(filter 1,$(ROTATING_HFI)),$(wildcard Bench/*.c)) $(wildcard $(CUBE)/Core/Src/*.c) \
 $(addprefix $(CUBE)/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_,$(addsuffix .c,$(HAL_NAMES)))
C_SOURCES := $(filter-out Tools/Electrical/motor_identification.c Tools/Electrical/identification_window.c,$(C_SOURCES))
ifeq ($(SIX_STEP_JOG),1)
C_SOURCES := $(filter-out Application/system.c,$(C_SOURCES))
else
C_SOURCES := $(filter-out Application/six_step_jog.c,$(C_SOURCES))
endif
ASM_SOURCES := $(CUBE)/startup_stm32g431xx.s
INCLUDES := MotorControl/Functions MotorControl/StateMachine $(USER_DIRS) $(CUBE)/Core/Inc $(CUBE)/Drivers/STM32G4xx_HAL_Driver/Inc \
 $(CUBE)/Drivers/STM32G4xx_HAL_Driver/Inc/Legacy \
 $(CUBE)/Drivers/CMSIS/Include $(CUBE)/Drivers/CMSIS/Device/ST/STM32G4xx/Include
MCU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CPPFLAGS := -DUSE_HAL_DRIVER -DSTM32G431xx $(addprefix -I,$(INCLUDES))
ifneq ($(CONTROL_CURRENT_BANDWIDTH_HZ),)
CPPFLAGS += -DCONTROL_CURRENT_BANDWIDTH_HZ=$(CONTROL_CURRENT_BANDWIDTH_HZ)
endif
ifeq ($(MOTOR_3508),1)
CPPFLAGS += -DMOTOR_3508
endif
ifeq ($(COMMISSION_ADC),1)
CPPFLAGS += -DCOMMISSION_ADC -DUSER_VECT_TAB_ADDRESS
endif
ifeq ($(CURRENT_SWEEP),1)
CPPFLAGS += -DCURRENT_SWEEP -DUSER_VECT_TAB_ADDRESS
ifeq ($(SWEEP_CENTERED_CURRENT),1)
CPPFLAGS += -DSWEEP_CENTERED_CURRENT
endif
ifeq ($(CURRENT_PAIR),0)
CPPFLAGS += -DCURRENT_SWEEP_UV_PAIR
endif
ifeq ($(M3508_BENCH),1)
CPPFLAGS += -DM3508_BENCH
endif
ifeq ($(M3508_LOW_SIGNAL),1)
CPPFLAGS += -DM3508_LOW_SIGNAL
endif
ifeq ($(M3508_BANDWIDTH_FINE),1)
CPPFLAGS += -DM3508_BANDWIDTH_FINE
endif
ifeq ($(M3508_BANDWIDTH_300),1)
CPPFLAGS += -DM3508_BANDWIDTH_300
endif
ifeq ($(M3508_PI_TUNED),1)
CPPFLAGS += -DM3508_PI_TUNED
endif
ifeq ($(M3508_ADC_AUDIT),1)
CPPFLAGS += -DM3508_ADC_AUDIT
endif
ifeq ($(SWEEP_SWD),1)
CPPFLAGS += -DSWEEP_SWD
endif
ifeq ($(M3508_WINDING),1)
CPPFLAGS += -DM3508_WINDING
endif
ifeq ($(M3508_AXIS_PROBE),1)
# Reuse the winding bench's rotating terminal ADC bank and fixed bus protection.
CPPFLAGS += -DM3508_AXIS_PROBE -DM3508_WINDING
CPPFLAGS += -DAXIS_PROBE_CYCLES=$(AXIS_PROBE_CYCLES) -DAXIS_PROBE_MV=$(AXIS_PROBE_MV)
endif
ifeq ($(M3508_INDUCTANCE),1)
CPPFLAGS += -DM3508_INDUCTANCE
endif
ifeq ($(M3508_RESISTANCE),1)
CPPFLAGS += -DM3508_RESISTANCE
endif
endif
ifeq ($(SIX_STEP_JOG),1)
CPPFLAGS += -DSIX_STEP_JOG -DUSER_VECT_TAB_ADDRESS
endif
ifeq ($(BOARD_R010),1)
CPPFLAGS += -DBOARD_R010
endif
ifeq ($(UART_JOG),1)
CPPFLAGS += -DUART_JOG -DUSER_VECT_TAB_ADDRESS
endif
ifneq ($(strip $(HSO_VENDOR_DIR)),)
HSO_LIBS := $(HSO_VENDOR_DIR)/libHSO.a $(HSO_VENDOR_DIR)/libImpedCorr.a
CPPFLAGS += -DFIXP_PRECISION_FLOAT -DMOTOR_ENABLE_HSO -DARM_MATH_CM4 -I$(HSO_VENDOR_DIR) -I$(HSO_VENDOR_DIR)/dsp
C_SOURCES += $(HSO_VENDOR_DIR)/fixpmath.c $(HSO_VENDOR_DIR)/mathlib.c
endif
ifeq ($(IF_HSO_BASELINE_MODEL_SPEED),1)
CPPFLAGS += -DIF_HSO_BASELINE_MODEL_SPEED
endif
ifeq ($(IF_HSO_RAMP_FF_TRIAL),1)
CPPFLAGS += -DIF_HSO_RAMP_FF_TRIAL
endif
ifeq ($(ROTATING_HFI),1)
CPPFLAGS += -DROTATING_HFI
ifeq ($(CONTINUOUS_HFI),1)
CPPFLAGS += -DCONTINUOUS_HFI
endif
ifneq ($(HFI_FW_TRIAL),1)
$(error The V3 rotating-HFI profile requires the common RUN handover)
endif
CPPFLAGS += -DHFI_FW_TRIAL
ifeq ($(HFI_PEAK_CAPTURE),1)
CPPFLAGS += -DHFI_PEAK_CAPTURE
endif
else
C_SOURCES := $(filter-out %/start_hfi.c %/rotating_hfi.c %/rotating_hfi_trial.c %/rotating_hfi_frame.c %/hfi_d_axis.c %/hfi_carrier.c %/hfi_polarity.c %/hfi_bias_probe.c %/hfi_flux_handoff.c %/hfi_startup.c,$(C_SOURCES))
endif
ifneq ($(PWM_HZ),)
CPPFLAGS += -DBOARD_PWM_FREQUENCY_HZ=$(PWM_HZ)
endif
ifneq ($(CREST_UPDATE),)
CPPFLAGS += -DBOARD_CREST_UPDATE=$(CREST_UPDATE)
endif
ifneq ($(CONTROL_HZ),)
CPPFLAGS += -DBOARD_CONTROL_TARGET_HZ=$(CONTROL_HZ)
endif
ifneq ($(CURRENT_PAIR),)
CPPFLAGS += -DBOARD_SELECT_CURRENT_PAIR=$(CURRENT_PAIR)
endif
ifneq ($(ROLLING_SCANS),)
CPPFLAGS += -DBOARD_TERMINAL_ROLLING_SCANS=$(ROLLING_SCANS)
endif
ifneq ($(SPEED_CONTROLLER),)
CPPFLAGS += -DSPEED_CONTROLLER_TYPE=$(SPEED_CONTROLLER)
endif
ifeq ($(BOARD_24V),1)
CPPFLAGS += -DBOARD_24V
endif
CFLAGS := $(MCU) -std=gnu11 -O3 -flto -g1 -Wall -Wextra -Werror -fno-math-errno -ffunction-sections -fdata-sections -fno-common -MMD -MP
LDFLAGS := $(MCU) -O3 -flto --specs=nano.specs --specs=nosys.specs "-T$(CUBE)/STM32G431XX_FLASH.ld" \
 "-TPlatform/Board/app_flash_limit.ld" "-Wl,--gc-sections,-z,noexecstack,--print-memory-usage,-Map=$(BUILD_DIR)/$(TARGET).map"
ifeq ($(CCM_FOC),1)
CPPFLAGS += -DBOARD_CCM_FOC
CCM_LINKER := Platform/Board/foc_ccm.ld
LDFLAGS += "-T$(CCM_LINKER)"
endif
OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o) $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))
ifeq ($(OS),Windows_NT)
SHELL := powershell.exe
.SHELLFLAGS := -NoProfile -Command
RUN := &
MKDIR = New-Item -ItemType Directory -Force -Path '$(BUILD_DIR)' | Out-Null
FLASH_REPORT = $$used = (Get-Item -LiteralPath '$(1)').Length; $$free = $(APP_FLASH_BYTES) - $$used; Write-Output "Application Flash: $$used B used, $$free B free (release budget $(RELEASE_FLASH_BUDGET_BYTES) B)"; $(if $(2),if ($$used -gt $(RELEASE_FLASH_BUDGET_BYTES)) { Write-Error "Release Flash budget exceeded by $$($$used - $(RELEASE_FLASH_BUDGET_BYTES)) B"; exit 1 })
else
MKDIR = mkdir -p "$(BUILD_DIR)"
FLASH_REPORT = used=$$(wc -c < "$(1)"); printf 'Application Flash: %s B used, %s B free (release budget $(RELEASE_FLASH_BUDGET_BYTES) B)\n' "$$used" "$$(( $(APP_FLASH_BYTES) - used ))"; $(if $(2),if [ "$$used" -gt $(RELEASE_FLASH_BUDGET_BYTES) ]; then printf 'Release Flash budget exceeded by %s B\n' "$$(( used - $(RELEASE_FLASH_BUDGET_BYTES) ))" >&2; exit 1; fi)
endif
# Use the ARMv7E-M word-copy routines on the high-frequency sample path.
# All other runtime functions retain the compact nano library.
ARM_LIBC := $(shell $(RUN) "$(CC)" $(MCU) "-print-file-name=libc.a")
MEMORY_OBJECTS := $(addprefix $(BUILD_DIR)/,libc_a-memcpy.o libc_a-memset.o)
$(MEMORY_OBJECTS): $(BUILD_DIR)/%: | $(BUILD_DIR)
	$(RUN) "$(PREFIX)ar" x --output="$(BUILD_DIR)" "$(ARM_LIBC)" "$(@F)"

.PHONY: all release
all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex
release: all
	@$(call FLASH_REPORT,$(BUILD_DIR)/$(TARGET).bin,strict)

$(BUILD_DIR):
	$(MKDIR)

# Initialization, instrumentation and communication are outside the fast current law.
compact_names := main adc usart project_config motor_profiler motor_identification can_protocol \
 stm32g4xx_hal_opamp stm32g4xx_hal_dac stm32g4xx_hal_dac_ex \
 stm32g4xx_hal_rcc stm32g4xx_hal_rcc_ex stm32g4xx_hal_gpio stm32g4xx_hal_fdcan stm32g4xx_hal_tim stm32g4xx_hal_tim_ex
compact_names += fdcan i2c opamp tim spi gpio gate_driver encoder stm32g4xx_hal_uart stm32g4xx_hal_spi stm32g4xx_hal_i2c
# Match the compact board and startup build used for sampling-window validation.
# Keep the current regulator and its dispatcher on the normal fast-path flags.
compact_names += board board_timing timing_solver flying_start encoder_protocol \
 hso_observer sto_pll fixpmath mathlib app scheduler uart_driver pwm_driver \
 stm32g4xx_hal_dma stm32g4xx_hal_pwr_ex stm32g4xx_hal_adc stm32g4xx_hal_adc_ex \
 stm32g4xx_hal stm32g4xx_hal_flash stm32g4xx_hal_cordic
compact_names := $(filter-out hso_observer,$(compact_names))
compact_names += dq_pi_tuner can_driver system swd_debug
compact_names += motor_reference start_if motor_supervisor motor_registry motor_run failure_policy speed_controller pid ladrc_speed sliding_speed protection motor_tuning
# These initializers and Flash maintenance routines run outside the current loop.
compact_names += cordic dma dac stm32g4xx_hal_flash_ex stm32g4xx_hal_flash_ramfunc
compact_objects := $(addprefix $(BUILD_DIR)/,$(addsuffix .o,$(compact_names)))
$(compact_objects): CFLAGS += -Os
$(compact_objects): Makefile
$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(RUN) "$(CC)" $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s | $(BUILD_DIR)
	$(RUN) "$(CC)" $(MCU) -x assembler-with-cpp -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(MEMORY_OBJECTS) $(HSO_LIBS) $(CUBE)/STM32G431XX_FLASH.ld Platform/Board/app_flash_limit.ld $(CCM_LINKER) Makefile
	$(RUN) "$(CC)" $(LDFLAGS) $(OBJECTS) $(MEMORY_OBJECTS) "-Wl,--start-group" $(HSO_LIBS) -lc -lm -lnosys "-Wl,--end-group" -o $@
	$(RUN) "$(SIZE)" $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(RUN) "$(OBJCOPY)" -O binary $< $@
	@$(call FLASH_REPORT,$@)

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(RUN) "$(OBJCOPY)" -O ihex $< $@

-include $(wildcard $(BUILD_DIR)/*.d)
