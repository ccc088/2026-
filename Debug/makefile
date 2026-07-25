################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

CG_TOOL_ROOT := D:/Program_code/CCStudio/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS

GEN_OPTS__FLAG := @"./device.opt" 
GEN_CMDS__FLAG := -Wl,-l"./device_linker.cmd" 

ORDERED_OBJS += \
"./ModeTesting.o" \
"./ti_msp_dl_config.o" \
"./startup_mspm0g350x_ticlang.o" \
"./Drive/Control/LADRC.o" \
"./Drive/Control/PID.o" \
"./Drive/Control/motor.o" \
"./Drive/Encoder/encoder.o" \
"./Drive/KEY.o" \
"./Drive/TB6612.o" \
"./Drive/MPU6050/inv_mpu.o" \
"./Drive/MPU6050/inv_mpu_dmp_motion_driver.o" \
"./Drive/MPU6050/mpu6050.o" \
"./Drive/MPU6050/mspm0_i2c.o" \
"./Drive/MSPM0/clock.o" \
"./Drive/MSPM0/interrupt.o" \
"./Drive/OLED-hardware-i2c/oled_hardware_i2c.o" \
"./Drive/Serial/serial.o" \
"./Drive/Tracking/Track.o" \
"./Drive/WIT/wit.o" \
$(GEN_CMDS__FLAG) \
-Wl,-ldevice.cmd.genlibs \
-Wl,-llibc.a \

-include ../makefile.init

RM := DEL /F
RMDIR := RMDIR /S/Q

# All of the sources participating in the build are defined here
-include sources.mk
-include subdir_vars.mk
-include Drive/Control/subdir_vars.mk
-include Drive/Encoder/subdir_vars.mk
-include Drive/subdir_vars.mk
-include Drive/MPU6050/subdir_vars.mk
-include Drive/MSPM0/subdir_vars.mk
-include Drive/OLED-hardware-i2c/subdir_vars.mk
-include Drive/Serial/subdir_vars.mk
-include Drive/Tracking/subdir_vars.mk
-include Drive/WIT/subdir_vars.mk
-include tools/vendor/bin/subdir_vars.mk
-include subdir_rules.mk
-include Drive/Control/subdir_rules.mk
-include Drive/Encoder/subdir_rules.mk
-include Drive/subdir_rules.mk
-include Drive/MPU6050/subdir_rules.mk
-include Drive/MSPM0/subdir_rules.mk
-include Drive/OLED-hardware-i2c/subdir_rules.mk
-include Drive/Serial/subdir_rules.mk
-include Drive/Tracking/subdir_rules.mk
-include Drive/WIT/subdir_rules.mk
-include tools/vendor/bin/subdir_rules.mk
-include objects.mk

ifneq ($(MAKECMDGOALS),clean)
ifneq ($(strip $(C55_DEPS)),)
-include $(C55_DEPS)
endif
ifneq ($(strip $(C_UPPER_DEPS)),)
-include $(C_UPPER_DEPS)
endif
ifneq ($(strip $(S67_DEPS)),)
-include $(S67_DEPS)
endif
ifneq ($(strip $(S62_DEPS)),)
-include $(S62_DEPS)
endif
ifneq ($(strip $(S_DEPS)),)
-include $(S_DEPS)
endif
ifneq ($(strip $(OPT_DEPS)),)
-include $(OPT_DEPS)
endif
ifneq ($(strip $(C??_DEPS)),)
-include $(C??_DEPS)
endif
ifneq ($(strip $(ASM_UPPER_DEPS)),)
-include $(ASM_UPPER_DEPS)
endif
ifneq ($(strip $(S??_DEPS)),)
-include $(S??_DEPS)
endif
ifneq ($(strip $(C64_DEPS)),)
-include $(C64_DEPS)
endif
ifneq ($(strip $(CXX_DEPS)),)
-include $(CXX_DEPS)
endif
ifneq ($(strip $(S64_DEPS)),)
-include $(S64_DEPS)
endif
ifneq ($(strip $(CLA_DEPS)),)
-include $(CLA_DEPS)
endif
ifneq ($(strip $(S55_DEPS)),)
-include $(S55_DEPS)
endif
ifneq ($(strip $(SV7A_DEPS)),)
-include $(SV7A_DEPS)
endif
ifneq ($(strip $(C62_DEPS)),)
-include $(C62_DEPS)
endif
ifneq ($(strip $(C67_DEPS)),)
-include $(C67_DEPS)
endif
ifneq ($(strip $(K_DEPS)),)
-include $(K_DEPS)
endif
ifneq ($(strip $(C_DEPS)),)
-include $(C_DEPS)
endif
ifneq ($(strip $(CC_DEPS)),)
-include $(CC_DEPS)
endif
ifneq ($(strip $(C++_DEPS)),)
-include $(C++_DEPS)
endif
ifneq ($(strip $(C43_DEPS)),)
-include $(C43_DEPS)
endif
ifneq ($(strip $(S43_DEPS)),)
-include $(S43_DEPS)
endif
ifneq ($(strip $(ASM_DEPS)),)
-include $(ASM_DEPS)
endif
ifneq ($(strip $(S_UPPER_DEPS)),)
-include $(S_UPPER_DEPS)
endif
ifneq ($(strip $(CPP_DEPS)),)
-include $(CPP_DEPS)
endif
ifneq ($(strip $(SA_DEPS)),)
-include $(SA_DEPS)
endif
endif

-include ../makefile.defs

# Add inputs and outputs from these tool invocations to the build variables 
EXE_OUTPUTS += \
ModuleTesting.out 

EXE_OUTPUTS__QUOTED += \
"ModuleTesting.out" 


# All Target
all: $(OBJS) $(GEN_CMDS)
	@$(MAKE) --no-print-directory -Onone "ModuleTesting.out"

# Tool invocations
ModuleTesting.out: $(OBJS) $(GEN_CMDS)
	@echo 'Arm Linker - building target: "$@"'
	"D:/Program_code/CCStudio/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O2 -gdwarf-3 -Wall -Wl,-m"ModuleTesting.map" -Wl,-i"D:/Program_code/CCStudio/mspm0_sdk_2_10_00_04/source" -Wl,-i"C:/Users/coolCHEN/workspace_ccstheia/ModuleTesting(updata)/ModuleTesting(upset)/ModuleTesting2" -Wl,-i"C:/Users/coolCHEN/workspace_ccstheia/ModuleTesting(updata)/ModuleTesting(upset)/ModuleTesting2/Debug/syscfg" -Wl,-i"D:/Program_code/CCStudio/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/lib" -Wl,--diag_wrap=off -Wl,--display_error_number -Wl,--warn_sections -Wl,--xml_link_info="ModuleTesting_linkInfo.xml" -Wl,--rom_model -o "ModuleTesting.out" $(ORDERED_OBJS)
	@echo 'Finished building target: "$@"'
	@echo ' '

# Other Targets
clean:
	-$(RM) $(GEN_MISC_FILES__QUOTED)$(GEN_FILES__QUOTED)$(EXE_OUTPUTS__QUOTED)
	-$(RM) "ModeTesting.o" "ti_msp_dl_config.o" "startup_mspm0g350x_ticlang.o" "Drive\Control\LADRC.o" "Drive\Control\PID.o" "Drive\Control\motor.o" "Drive\Encoder\encoder.o" "Drive\KEY.o" "Drive\TB6612.o" "Drive\MPU6050\inv_mpu.o" "Drive\MPU6050\inv_mpu_dmp_motion_driver.o" "Drive\MPU6050\mpu6050.o" "Drive\MPU6050\mspm0_i2c.o" "Drive\MSPM0\clock.o" "Drive\MSPM0\interrupt.o" "Drive\OLED-hardware-i2c\oled_hardware_i2c.o" "Drive\Serial\serial.o" "Drive\Tracking\Track.o" "Drive\WIT\wit.o" 
	-$(RM) "ModeTesting.d" "ti_msp_dl_config.d" "startup_mspm0g350x_ticlang.d" "Drive\Control\LADRC.d" "Drive\Control\PID.d" "Drive\Control\motor.d" "Drive\Encoder\encoder.d" "Drive\KEY.d" "Drive\TB6612.d" "Drive\MPU6050\inv_mpu.d" "Drive\MPU6050\inv_mpu_dmp_motion_driver.d" "Drive\MPU6050\mpu6050.d" "Drive\MPU6050\mspm0_i2c.d" "Drive\MSPM0\clock.d" "Drive\MSPM0\interrupt.d" "Drive\OLED-hardware-i2c\oled_hardware_i2c.d" "Drive\Serial\serial.d" "Drive\Tracking\Track.d" "Drive\WIT\wit.d" 
	-@echo ' '

.PHONY: all clean dependents
.SECONDARY:

-include ../makefile.targets

